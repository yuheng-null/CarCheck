#ifndef CC_WASM_ABS
#define CC_WASM_ABS
static inline int abs(int v) { return v<0 ? -v : v; }
#endif
