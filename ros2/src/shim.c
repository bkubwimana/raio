// A ROS 2 subscription that takes serialized messages, for any installed message type.
//
// The type support is loaded by name at runtime from lib<package>__rosidl_typesupport_c.so, so
// no message type needs code generated for it. Rust calls these functions through raio-ros2.

#include <dlfcn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <rcl/error_handling.h>
#include <rcl/rcl.h>
#include <rcl/wait.h>
#include <rmw/serialized_message.h>
#include <rosidl_runtime_c/message_type_support_struct.h>

typedef struct raio_ros_subscription {
  rcl_context_t context;
  rcl_node_t node;
  rcl_subscription_t subscription;
  rcl_wait_set_t wait_set;
  rcl_serialized_message_t message;
  int stage;  // How far `raio_ros_open` got, so that `raio_ros_close` undoes only that.
} raio_ros_subscription;

static void set_error(char *error, size_t size, const char *what) {
  snprintf(error, size, "%s: %s", what, rcl_get_error_string().str);
  rcl_reset_error();
}

// "sensor_msgs/msg/Image" -> the C type support of sensor_msgs/msg/Image.
static const rosidl_message_type_support_t *load_type_support(
    const char *type, char *error, size_t size) {
  char package[256], name[256];
  if (sscanf(type, "%255[^/]/msg/%255s", package, name) != 2) {
    snprintf(error, size, "%s is not a message type such as sensor_msgs/msg/Image", type);
    return NULL;
  }
  char library[600], symbol[700];
  snprintf(library, sizeof library, "lib%s__rosidl_typesupport_c.so", package);
  snprintf(symbol, sizeof symbol,
           "rosidl_typesupport_c__get_message_type_support_handle__%s__msg__%s", package, name);
  // The library stays loaded for the life of the process, as its type support must.
  void *handle = dlopen(library, RTLD_NOW | RTLD_GLOBAL);
  if (handle == NULL) {
    snprintf(error, size, "cannot load %s: %s", library, dlerror());
    return NULL;
  }
  typedef const rosidl_message_type_support_t *(*getter)(void);
  getter get = (getter)dlsym(handle, symbol);
  if (get == NULL) {
    snprintf(error, size, "%s has no message type %s", library, type);
    return NULL;
  }
  return get();
}

// Cleanup cannot do anything about a failure, so its results are discarded on purpose.
static void ignore(int result) { (void)result; }

void raio_ros_close(raio_ros_subscription *s) {
  if (s == NULL) return;
  if (s->stage >= 5) ignore(rmw_serialized_message_fini(&s->message));
  if (s->stage >= 4) ignore(rcl_wait_set_fini(&s->wait_set));
  if (s->stage >= 3) ignore(rcl_subscription_fini(&s->subscription, &s->node));
  if (s->stage >= 2) ignore(rcl_node_fini(&s->node));
  if (s->stage >= 1) {
    ignore(rcl_shutdown(&s->context));
    ignore(rcl_context_fini(&s->context));
  }
  rcl_reset_error();
  free(s);
}

// Open a subscription to `topic` with keep-last history of `depth`, reliable or best effort.
// Return NULL and describe the problem in `error` if it cannot be opened.
raio_ros_subscription *raio_ros_open(const char *node_name, const char *topic, const char *type,
                                     size_t depth, int reliable, char *error, size_t size) {
  const rosidl_message_type_support_t *type_support = load_type_support(type, error, size);
  if (type_support == NULL) return NULL;
  raio_ros_subscription *s = calloc(1, sizeof *s);
  rcl_allocator_t allocator = rcutils_get_default_allocator();

  rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
  if (rcl_init_options_init(&init_options, allocator) != RCL_RET_OK) {
    set_error(error, size, "cannot initialize ROS options");
    raio_ros_close(s);
    return NULL;
  }
  s->context = rcl_get_zero_initialized_context();
  rcl_ret_t ret = rcl_init(0, NULL, &init_options, &s->context);
  ignore(rcl_init_options_fini(&init_options));
  if (ret != RCL_RET_OK) {
    set_error(error, size, "cannot initialize ROS");
    raio_ros_close(s);
    return NULL;
  }
  s->stage = 1;

  s->node = rcl_get_zero_initialized_node();
  rcl_node_options_t node_options = rcl_node_get_default_options();
  if (rcl_node_init(&s->node, node_name, "", &s->context, &node_options) != RCL_RET_OK) {
    set_error(error, size, "cannot create the ROS node");
    raio_ros_close(s);
    return NULL;
  }
  s->stage = 2;

  s->subscription = rcl_get_zero_initialized_subscription();
  rcl_subscription_options_t options = rcl_subscription_get_default_options();
  options.qos.history = RMW_QOS_POLICY_HISTORY_KEEP_LAST;
  options.qos.depth = depth;
  options.qos.reliability =
      reliable ? RMW_QOS_POLICY_RELIABILITY_RELIABLE : RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT;
  if (rcl_subscription_init(&s->subscription, &s->node, type_support, topic, &options) !=
      RCL_RET_OK) {
    set_error(error, size, "cannot subscribe");
    raio_ros_close(s);
    return NULL;
  }
  s->stage = 3;

  s->wait_set = rcl_get_zero_initialized_wait_set();
  if (rcl_wait_set_init(&s->wait_set, 1, 0, 0, 0, 0, 0, &s->context, allocator) != RCL_RET_OK) {
    set_error(error, size, "cannot create the wait set");
    raio_ros_close(s);
    return NULL;
  }
  s->stage = 4;

  s->message = rmw_get_zero_initialized_serialized_message();
  if (rmw_serialized_message_init(&s->message, 0, &allocator) != RMW_RET_OK) {
    snprintf(error, size, "cannot allocate the message buffer");
    raio_ros_close(s);
    return NULL;
  }
  s->stage = 5;
  return s;
}

// Take the next message, waiting up to `timeout_ns` for one. Return 1 and point `data` at its
// serialized bytes, valid until the next call; 0 if none arrived in time; -1 on an error.
int raio_ros_take(raio_ros_subscription *s, int64_t timeout_ns, const uint8_t **data,
                  size_t *length, char *error, size_t size) {
  for (int attempt = 0; attempt < 2; attempt++) {
    rcl_ret_t ret = rcl_take_serialized_message(&s->subscription, &s->message, NULL, NULL);
    if (ret == RCL_RET_OK) {
      *data = s->message.buffer;
      *length = s->message.buffer_length;
      return 1;
    }
    if (ret != RCL_RET_SUBSCRIPTION_TAKE_FAILED) {
      set_error(error, size, "cannot take a message");
      return -1;
    }
    if (attempt == 1) return 0;
    if (rcl_wait_set_clear(&s->wait_set) != RCL_RET_OK ||
        rcl_wait_set_add_subscription(&s->wait_set, &s->subscription, NULL) != RCL_RET_OK) {
      set_error(error, size, "cannot wait");
      return -1;
    }
    ret = rcl_wait(&s->wait_set, timeout_ns);
    if (ret == RCL_RET_TIMEOUT) return 0;
    if (ret != RCL_RET_OK) {
      set_error(error, size, "cannot wait");
      return -1;
    }
  }
  return 0;
}
