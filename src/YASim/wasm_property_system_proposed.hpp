// wasm_property_system.hpp - Property tree for WASM, SGProperty-lite compatible
#ifndef WASM_PROPERTY_SYSTEM_HPP
#define WASM_PROPERTY_SYSTEM_HPP

#include <string>
#include <map>
#include <memory>
#include <vector>
#include <functional>
#include <cstdio>
#include <cassert>
#include <cstring>
#include <emscripten/emscripten.h>

// Forward declare for typedef
class WASMPropertyNode;

// Smart pointer typedef to mimic SimGear code. These pointers are non-owning
// views into a tree that is owned by WASMPropertyTree. They use a no-op deleter.
typedef std::shared_ptr<WASMPropertyNode> SGPropertyNode_ptr;

// Utility: no-op deleter for SGPropertyNode_ptr
static inline SGPropertyNode_ptr make_view_ptr(WASMPropertyNode* p) {
    return SGPropertyNode_ptr(p, [](WASMPropertyNode*){/* no-op; tree owns nodes */});
}

// --- Minimal, path-aware property node ---
class WASMPropertyNode {
public:
    WASMPropertyNode(WASMPropertyNode* parent, std::string name)
        : _parent(parent), _name(std::move(name))
    {
        if (_parent) {
            if (_parent->_path.empty()) _path = _name;
            else _path = _parent->_path + "/" + _name;
        } else {
            _path = "/"; // root
        }
    }

    // ----- Tree navigation -----
    const std::string& getName() const { return _name; }
    const std::string& getPath() const { return _path; }
    WASMPropertyNode* getParent() const { return _parent; }

    // Get (and optionally create) a direct child by literal key ("foo", "bar[0]", etc.)
    WASMPropertyNode* getChild(const std::string& key, bool createIfMissing=false) {
        auto it = _children.find(key);
        if (it != _children.end()) return it->second.get();
        if (!createIfMissing) return nullptr;
        auto node = std::make_unique<WASMPropertyNode>(this, key);
        auto* raw = node.get();
        _children.emplace(key, std::move(node));
        return raw;
    }

    // Get (and optionally create) a node by slash-separated path. Absolute or relative.
    WASMPropertyNode* getNode(const std::string& path, bool createIfMissing=false) {
        if (path.empty()) return this;
        // Absolute path starts from root
        if (path[0] == '/') {
            WASMPropertyNode* root = this;
            while (root->_parent) root = root->_parent;
            return root->getNode(path.substr(1), createIfMissing);
        }
        size_t pos = 0; WASMPropertyNode* cur = this;
        while (pos <= path.size()) {
            size_t slash = path.find('/', pos);
            std::string token = (slash == std::string::npos) ? path.substr(pos) : path.substr(pos, slash-pos);
            if (!token.empty() && token != ".") {
                if (token == "..") { cur = cur->_parent ? cur->_parent : cur; }
                else {
                    cur = cur->getChild(token, createIfMissing);
                    if (!cur) return nullptr;
                }
            }
            if (slash == std::string::npos) break;
            pos = slash + 1;
        }
        return cur;
    }

    // Convenience wrappers that return non-owning smart pointers
    SGPropertyNode_ptr getChildPtr(const std::string& key, bool createIfMissing=false) {
        return make_view_ptr(getChild(key, createIfMissing));
    }
    SGPropertyNode_ptr getNodePtr(const std::string& p, bool createIfMissing=false) {
        return make_view_ptr(getNode(p, createIfMissing));
    }

    // ----- Value access on THIS node -----
    double getDoubleValue() const { return _numValue; }
    float  getFloatValue()  const { return static_cast<float>(_numValue); }
    int    getIntValue()    const { return static_cast<int>(_numValue); }
    bool   getBoolValue()   const { return _numValue != 0.0; }
    const std::string& getStringValue() const { return _strValue; }

    void setDoubleValue(double v) { _numValue = v; notify(); }
    void setFloatValue(float v)   { setDoubleValue(v); }
    void setIntValue(int v)       { setDoubleValue(v); }
    void setBoolValue(bool v)     { setDoubleValue(v ? 1.0 : 0.0); }
    void setStringValue(const std::string& v) { _strValue = v; notify(/*stringOnly*/true); }

    // ----- Path-based access (relative or absolute) -----
    // Getters: return default if path missing
    double getDoubleValue(const std::string& path, double def=0.0) {
        WASMPropertyNode* n = getNode(path, /*create*/false);
        return n ? n->getDoubleValue() : def;
    }
    float getFloatValue(const std::string& path, float def=0.f) {
        WASMPropertyNode* n = getNode(path, false);
        return n ? n->getFloatValue() : def;
    }
    int getIntValue(const std::string& path, int def=0) {
        WASMPropertyNode* n = getNode(path, false);
        return n ? n->getIntValue() : def;
    }
    bool getBoolValue(const std::string& path, bool def=false) {
        WASMPropertyNode* n = getNode(path, false);
        return n ? n->getBoolValue() : def;
    }
    std::string getStringValue(const std::string& path, const std::string& def="") {
        WASMPropertyNode* n = getNode(path, false);
        return n ? n->getStringValue() : def;
    }

    // Setters: create intermediate nodes if needed
    void setDoubleValue(const std::string& path, double v) {
        WASMPropertyNode* n = getNode(path, /*create*/true);
        n->setDoubleValue(v);
    }
    void setFloatValue(const std::string& path, float v) { setDoubleValue(path, v); }
    void setIntValue(const std::string& path, int v)     { setDoubleValue(path, v); }
    void setBoolValue(const std::string& path, bool v)   { setDoubleValue(path, v ? 1.0 : 0.0); }
    void setStringValue(const std::string& path, const std::string& v) {
        WASMPropertyNode* n = getNode(path, /*create*/true);
        n->setStringValue(v);
    }

    // ----- Debug -----
    void dump(int depth=0) const {
        auto indent = [](int n){ for (int i=0;i<n;i++) std::printf("  "); };
        indent(depth);
        if (_path == "/") std::printf("/\n");
        else std::printf("%s : %g\n", _path.c_str(), _numValue);
        for (auto& kv : _children) kv.second->dump(depth+1);
    }

private:
    void notify(bool stringOnly=false) {
        // Only notify if we have a stable, non-empty path (i.e., not detached)
        if (!_path.empty()) {
            if (stringOnly) {
                EM_ASM_({
                    if (window.YASim && window.YASim.onPropertyString) {
                        window.YASim.onPropertyString(UTF8ToString($0), UTF8ToString($1));
                    }
                }, _path.c_str(), _strValue.c_str());
            } else {
                EM_ASM_({
                    if (window.YASim && window.YASim.onPropertyChange) {
                        window.YASim.onPropertyChange(UTF8ToString($0), $1);
                    }
                }, _path.c_str(), _numValue);
            }
        }
    }

    WASMPropertyNode* _parent = nullptr;
    std::string _name;     // key under parent (can include [idx])
    std::string _path;     // absolute path for notifications/dumps

    // value storage (numeric + string). Keep simple for WASM bridge
    double _numValue = 0.0;
    std::string _strValue;

    std::map<std::string, std::unique_ptr<WASMPropertyNode>> _children;
};

// --- Singleton tree holder ---
class WASMPropertyTree {
public:
    static WASMPropertyNode* getRoot() {
        if (!_root) _root = std::make_unique<WASMPropertyNode>(nullptr, "");
        return _root.get();
    }
    static void reset() { _root.reset(); }

    // Convenience passthroughs
    static SGPropertyNode_ptr getNode(const std::string& path, bool createIfMissing=false) {
        return make_view_ptr(getRoot()->getNode(path, createIfMissing));
    }
};

// ----- C helpers for quick JS interop/testing -----
extern "C" {
    EMSCRIPTEN_KEEPALIVE
    void wasm_set_float(const char* path, float v) {
        WASMPropertyTree::getRoot()->setFloatValue(path, v);
    }
    EMSCRIPTEN_KEEPALIVE
    float wasm_get_float(const char* path) {
        return WASMPropertyTree::getRoot()->getFloatValue(path, 0.f);
    }
    EMSCRIPTEN_KEEPALIVE
    void wasm_set_string(const char* path, const char* v) {
        WASMPropertyTree::getRoot()->setStringValue(path, v ? std::string(v) : std::string());
    }
    EMSCRIPTEN_KEEPALIVE
    const char* wasm_get_string(const char* path) {
        static std::string s; // return pointer valid until next call
        s = WASMPropertyTree::getRoot()->getStringValue(path, "");
        return s.c_str();
    }
    EMSCRIPTEN_KEEPALIVE
    void wasm_dump_properties() {
        std::puts("=== Property Tree Dump ===");
        WASMPropertyTree::getRoot()->dump();
    }
    EMSCRIPTEN_KEEPALIVE
    void wasm_reset_properties() { WASMPropertyTree::reset(); }
}

// ------- Usage notes -------
// 1) Path-based access from a generic node (often root):
//     auto* root = WASMPropertyTree::getRoot();
//     float v = root->getFloatValue("fdm/velocities/vx-kts");
//     root->setFloatValue("controls/engines/engine[0]/throttle", 0.75f);
//
// 2) Handles (like SimGear): cache a node pointer for fast no-arg access:
//     SGPropertyNode_ptr _vxN = WASMPropertyTree::getNode("fdm/velocities/vx-kts", true);
//     _vxN->setFloatValue(123.0f);            // no path arg needed
//     float vx = _vxN->getFloatValue();
//
// 3) Relative paths also work from any node:
//     _aircraftNode->setFloatValue("mass/total-lbs", gross);
//
// Notes: keys support literal tokens like "engine[0]". If you pass that exact
// string in paths, it will be treated as a single child key, similar to SG.

// Static storage definition
static std::unique_ptr<WASMPropertyNode> WASMPropertyTree__root_storage; // not used; avoid ODR clashes
inline std::unique_ptr<WASMPropertyNode>& wasm_internal_root_holder() {
    // Use a function-local static to ensure one definition across TUs when header-only
    static std::unique_ptr<WASMPropertyNode> _root;
    return _root;
}

// Redirect WASMPropertyTree to use the function-local static above
inline std::unique_ptr<WASMPropertyNode>& _wasm_prop_root() { return wasm_internal_root_holder(); }

// Redefine methods using the single storage location
inline WASMPropertyNode* WASMPropertyTree::getRoot() {
    auto& _root = _wasm_prop_root();
    if (!_root) _root = std::make_unique<WASMPropertyNode>(nullptr, "");
    return _root.get();
}
inline void WASMPropertyTree::reset() {
    _wasm_prop_root().reset();
}

#endif // WASM_PROPERTY_SYSTEM_HPP
