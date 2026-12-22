#include <stdint.h>

__attribute__((import_module("env"), import_name("on_node_result")))
extern void js_on_node_result(int64_t node_id, const uint8_t* data);

struct ObserverCtx {
  void* vtable[12];
};

static void record_node_result_trampoline(void* ctx, int64_t node_id,
                                          const uint8_t* data) {
  (void)ctx;
  js_on_node_result(node_id, data);
}

static struct ObserverCtx g_observer_ctx;

void* get_observer_ctx(void) {
  g_observer_ctx.vtable[8] = (void*)record_node_result_trampoline;
  return &g_observer_ctx;
}
