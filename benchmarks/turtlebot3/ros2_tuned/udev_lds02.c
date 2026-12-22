/* Stands in for the USB lookup in ROBOTIS's ld08_driver, which only opens a scanner that
 * udev lists as a CP2102 adapter. Loaded with LD_PRELOAD, it lists one: the port in
 * $BURGER_LIDAR. The driver itself is not changed.
 *   gcc -shared -fPIC -o udev_lds02.so udev_lds02.c */
#include <stdlib.h>

struct udev; struct udev_enumerate; struct udev_list_entry; struct udev_device;
static int one;

struct udev *udev_new(void) { return (struct udev *)&one; }
struct udev *udev_unref(struct udev *u) { (void)u; return NULL; }
struct udev_enumerate *udev_enumerate_new(struct udev *u) { (void)u; return (struct udev_enumerate *)&one; }
struct udev_enumerate *udev_enumerate_unref(struct udev_enumerate *e) { (void)e; return NULL; }
int udev_enumerate_add_match_subsystem(struct udev_enumerate *e, const char *s) { (void)e; (void)s; return 0; }
int udev_enumerate_scan_devices(struct udev_enumerate *e) { (void)e; return 0; }
struct udev_list_entry *udev_enumerate_get_list_entry(struct udev_enumerate *e) { (void)e; return (struct udev_list_entry *)&one; }
struct udev_list_entry *udev_list_entry_get_next(struct udev_list_entry *l) { (void)l; return NULL; }
const char *udev_list_entry_get_name(struct udev_list_entry *l) { (void)l; return "/sys/burger"; }
struct udev_device *udev_device_new_from_syspath(struct udev *u, const char *p) { (void)u; (void)p; return (struct udev_device *)&one; }
const char *udev_device_get_devnode(struct udev_device *d) { (void)d; return getenv("BURGER_LIDAR"); }
struct udev_device *udev_device_get_parent_with_subsystem_devtype(struct udev_device *d, const char *s, const char *t) { (void)s; (void)t; return d; }
const char *udev_device_get_sysattr_value(struct udev_device *d, const char *a) { (void)d; (void)a; return "CP2102 USB to UART Bridge Controller"; }
struct udev_device *udev_device_unref(struct udev_device *d) { (void)d; return NULL; }
