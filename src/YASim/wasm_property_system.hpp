// wasm_property_system.hpp - Complete property system for WASM
#ifndef WASM_PROPERTY_SYSTEM_HPP
#define WASM_PROPERTY_SYSTEM_HPP

#include <string>
#include <map>
#include <memory>
#include <vector>
#include <cstdio>
#include <emscripten/emscripten.h>

// Forward declare for typedef
class WASMPropertyNode;

// Smart pointer typedef for compatibility
typedef std::shared_ptr<WASMPropertyNode> SGPropertyNode_ptr;

class WASMPropertyNode {
private:
    std::string _name;
    std::string _path;
    double _value;
    std::string _string_value;
    std::map<std::string, std::unique_ptr<WASMPropertyNode>> _children;
    WASMPropertyNode* _parent;
    
public:
    WASMPropertyNode(const std::string& name = "", WASMPropertyNode* parent = nullptr) 
        : _name(name), _value(0.0), _parent(parent) {
        if (_parent && !_parent->_path.empty()) {
            _path = _parent->_path + "/" + _name;
        } else {
            _path = _name;
        }
    }
    
    ~WASMPropertyNode() = default;
    
    // Value getters
    double getDoubleValue() const { return _value; }
    float getFloatValue() const { return (float)_value; }
    int getIntValue() const { return (int)_value; }
    bool getBoolValue() const { return _value != 0.0; }
    const char* getStringValue() const { return _string_value.c_str(); }
    
    // Value setters
    void setDoubleValue(double v) { 
        _value = v; 
        // Notify JavaScript if this is a monitored property
        if (!_path.empty()) {
            EM_ASM_({
                if (window.YASim && window.YASim.onPropertyChange) {
                    window.YASim.onPropertyChange(UTF8ToString($0), $1);
                }
            }, _path.c_str(), _value);
        }
    }
    void setFloatValue(float v) { setDoubleValue(v); }
    void setIntValue(int v) { setDoubleValue(v); }
    void setBoolValue(bool v) { setDoubleValue(v ? 1.0 : 0.0); }
    void setStringValue(const char* v) { 
        _string_value = v ? v : ""; 
        _value = 0.0; // String values don't have numeric representation
    }
    
    // Tree navigation - raw pointer versions
    WASMPropertyNode* getChild(const char* name, bool create = false) {
        return getChild(std::string(name), create);
    }
    
    WASMPropertyNode* getChild(const std::string& name, bool create = false) {
        auto it = _children.find(name);
        if (it != _children.end()) return it->second.get();
        if (create) {
            auto child = std::make_unique<WASMPropertyNode>(name, this);
            auto* ptr = child.get();
            _children[name] = std::move(child);
            return ptr;
        }
        return nullptr;
    }
    
    WASMPropertyNode* getChild(const char* name, int index, bool create = false) {
        // Handle indexed children like engines/engine[0]
        std::string indexed_name = std::string(name) + "[" + std::to_string(index) + "]";
        return getChild(indexed_name, create);
    }
    
    // SimGear compatibility: 3-parameter getChild returns shared_ptr
    SGPropertyNode_ptr getChild(const char* name, int index, int always_create) {
        // Third parameter is always 1 (true) in SimGear calls
        bool create = (always_create != 0);
        WASMPropertyNode* raw = getChild(name, index, create);
        return raw ? SGPropertyNode_ptr(raw, [](WASMPropertyNode*){}) : nullptr;
    }
    
    WASMPropertyNode* getNode(const char* path, bool create = false) {
        return getNode(std::string(path), create);
    }
    
    WASMPropertyNode* getNode(const std::string& path, bool create = false) {
        if (path.empty()) return this;
        
        size_t slash = path.find('/');
        if (slash == std::string::npos) {
            return getChild(path, create);
        }
        
        std::string first = path.substr(0, slash);
        std::string rest = path.substr(slash + 1);
        
        WASMPropertyNode* child = getChild(first, create);
        return child ? child->getNode(rest, create) : nullptr;
    }
    
    // SimGear-compatible shared_ptr methods 
    // These create non-owning shared_ptr wrappers around existing nodes
    SGPropertyNode_ptr getNode(const char* path, int index, bool create = false) {
        char buf[512];
        snprintf(buf, sizeof(buf), "%s[%d]", path, index);
        WASMPropertyNode* raw = getNode(buf, create);
        return raw ? SGPropertyNode_ptr(raw, [](WASMPropertyNode*){}) : nullptr;
    }
    
    // Aliases for compatibility
    void alias(WASMPropertyNode* target, bool write = true) {
        // Simple implementation - just copy the value
        if (target) {
            _value = target->_value;
            _string_value = target->_string_value;
        }
    }
    
    // Path information
    const std::string& getPath() const { return _path; }
    const std::string& getName() const { return _name; }
    
    // For debugging
    void dump(int indent = 0) const {
        for (int i = 0; i < indent; i++) printf("  ");
        printf("%s = %f (%s)\n", _name.c_str(), _value, _string_value.c_str());
        for (const auto& child : _children) {
            child.second->dump(indent + 1);
        }
    }
};

// Global property tree
class WASMPropertyTree {
private:
    static std::unique_ptr<WASMPropertyNode> _root;
    
public:
    static WASMPropertyNode* getRoot() {
        if (!_root) {
            _root = std::make_unique<WASMPropertyNode>("", nullptr);
        }
        return _root.get();
    }
    
    static void reset() {
        _root = std::make_unique<WASMPropertyNode>("", nullptr);
    }
};

// Global functions for FlightGear compatibility - return raw pointers
inline WASMPropertyNode* fgGetNode(const char* path, bool create = false) {
    if (!path || path[0] != '/') return nullptr;
    return WASMPropertyTree::getRoot()->getNode(path + 1, create); // Skip leading /
}

inline WASMPropertyNode* fgGetNode(const char* path, int index, bool create = false) {
    char buf[512];
    snprintf(buf, sizeof(buf), "%s[%d]", path, index);
    return fgGetNode(buf, create);
}

// Global functions that return shared_ptr for compatibility
inline SGPropertyNode_ptr fgGetNodePtr(const char* path, bool create = false) {
    WASMPropertyNode* raw = fgGetNode(path, create);
    return raw ? SGPropertyNode_ptr(raw, [](WASMPropertyNode*){}) : nullptr;
}

inline SGPropertyNode_ptr fgGetNodePtr(const char* path, int index, bool create = false) {
    WASMPropertyNode* raw = fgGetNode(path, index, create);
    return raw ? SGPropertyNode_ptr(raw, [](WASMPropertyNode*){}) : nullptr;
}

inline bool fgSetDouble(const char* name, double value) {
    WASMPropertyNode* node = fgGetNode(name, true);
    if (node) {
        node->setDoubleValue(value);
        return true;
    }
    return false;
}

inline bool fgSetFloat(const char* name, float value) {
    return fgSetDouble(name, value);
}

inline bool fgSetBool(const char* name, bool value) {
    WASMPropertyNode* node = fgGetNode(name, true);
    if (node) {
        node->setBoolValue(value);
        return true;
    }
    return false;
}

inline bool fgSetString(const char* name, const char* value) {
    WASMPropertyNode* node = fgGetNode(name, true);
    if (node) {
        node->setStringValue(value);
        return true;
    }
    return false;
}

inline double fgGetDouble(const char* name, double def = 0.0) {
    WASMPropertyNode* node = fgGetNode(name, false);
    return node ? node->getDoubleValue() : def;
}

inline float fgGetFloat(const char* name, float def = 0.0f) {
    return (float)fgGetDouble(name, def);
}

inline bool fgGetBool(const char* name, bool def = false) {
    WASMPropertyNode* node = fgGetNode(name, false);
    return node ? node->getBoolValue() : def;
}

/*
// WASM exports for JavaScript access
extern "C" {
    EMSCRIPTEN_KEEPALIVE
    double wasm_get_property_double(const char* path) {
        return fgGetDouble(path);
    }
    
    EMSCRIPTEN_KEEPALIVE
    void wasm_set_property_double(const char* path, double value) {
        fgSetDouble(path, value);
    }
    
    EMSCRIPTEN_KEEPALIVE
    bool wasm_get_property_bool(const char* path) {
        return fgGetBool(path);
    }
    
    EMSCRIPTEN_KEEPALIVE
    void wasm_set_property_bool(const char* path, bool value) {
        fgSetBool(path, value);
    }
    
    EMSCRIPTEN_KEEPALIVE
    void wasm_dump_properties() {
        printf("=== Property Tree Dump ===\n");
        WASMPropertyTree::getRoot()->dump();
    }
    
    EMSCRIPTEN_KEEPALIVE
    void wasm_reset_properties() {
        WASMPropertyTree::reset();
    }
}

// Static initialization
std::unique_ptr<WASMPropertyNode> WASMPropertyTree::_root = nullptr;
*/
#endif // WASM_PROPERTY_SYSTEM_HPP