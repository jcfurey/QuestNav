// Replay interface changes between Unity polls without touching the host network.
#include "publisher.h"
#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <stdio.h>
#include <string.h>

#define CHECK(test) do { if (!(test)) { fprintf(stderr, "line %d: %s\n", __LINE__, #test); return 1; } } while (0)

static struct ifaddrs wifi, ethernet, usb;
static unsigned usb_index = 5;

int getifaddrs(struct ifaddrs **out)
{
    *out = &wifi;
    return 0;
}

void freeifaddrs(struct ifaddrs *list) { (void)list; }

unsigned if_nametoindex(const char *name)
{
    return !strcmp(name, "wlan0") ? 1 : !strcmp(name, "eth0") ? 2 : usb_index;
}

int main(void)
{
    char out[INET_ADDRSTRLEN];
    const char *pin = "192.168.218.2";
    const unsigned up = IFF_UP | IFF_RUNNING;
    struct sockaddr_in a = {.sin_family = AF_INET}, b = a, c = a;
    inet_pton(AF_INET, "10.0.0.1", &a.sin_addr);
    inet_pton(AF_INET, "10.0.0.2", &b.sin_addr);
    inet_pton(AF_INET, pin, &c.sin_addr);
    wifi = (struct ifaddrs){.ifa_next = &ethernet, .ifa_name = "wlan0", .ifa_flags = up,
                            .ifa_addr = (struct sockaddr *)&a};
    ethernet = (struct ifaddrs){.ifa_next = &usb, .ifa_name = "eth0", .ifa_flags = up,
                                .ifa_addr = (struct sockaddr *)&b};
    usb = (struct ifaddrs){.ifa_name = "usb0", .ifa_flags = up, .ifa_addr = (struct sockaddr *)&c};
    CHECK(qn_wired_address(out, sizeof(out)) == 1 && !strcmp(out, pin));
    CHECK(qn_wired_interface("", out, sizeof(out)) == 5 && !strcmp(out, pin));
    usb_index = 9;
    CHECK(qn_wired_interface(pin, out, sizeof(out)) == 9 && !strcmp(out, pin));
    CHECK(!qn_wired_interface("192.168.218.3", out, sizeof(out)));
    CHECK(!qn_wired_interface("127.1", out, sizeof(out)));
    usb.ifa_flags = IFF_UP;
    CHECK(!qn_wired_interface(pin, out, sizeof(out)));
    CHECK(qn_wired_interface(NULL, out, sizeof(out)) == 2 && !strcmp(out, "10.0.0.2"));
    ethernet.ifa_flags = 0;
    CHECK(!qn_wired_address(out, sizeof(out)));
    CHECK(qn_wired_interface("10.0.0.1", out, sizeof(out)) == 1);
    usb.ifa_flags = up;
    usb.ifa_name = "rndis0";
    CHECK(qn_wired_interface("", out, sizeof(out)) == 9);
    CHECK(!qn_wired_interface(pin, out, 2));
    CHECK(!qn_wired_interface(pin, NULL, sizeof(out)));
    CHECK(!qn_wired_interface(pin, out, -1));
    usb_index = 0;
    CHECK(!qn_wired_interface(pin, out, sizeof(out)));
    return 0;
}
