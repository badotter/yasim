#include "wasm_property_system.hpp"

// Static initialization
std::unique_ptr<WASMPropertyNode> WASMPropertyTree::_root = nullptr;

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