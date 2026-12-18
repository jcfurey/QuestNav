#include "publisher.h"
#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <string.h>

unsigned qn_wired_interface(const char *address, char *out, int capacity)
{
    const int pinned = address && *address;
    struct in_addr requested;
    struct ifaddrs *interfaces;
    if (!out || capacity <= 0 || (pinned && inet_pton(AF_INET, address, &requested) != 1) ||
        getifaddrs(&interfaces) != 0)
        return 0;
    int best = 0;
    unsigned index = 0;
    for (struct ifaddrs *i = interfaces; i; i = i->ifa_next) {
        if (!i->ifa_addr || i->ifa_addr->sa_family != AF_INET || !(i->ifa_flags & IFF_UP) ||
            !(i->ifa_flags & IFF_RUNNING))
            continue;
        const struct in_addr *ip = &((struct sockaddr_in *)i->ifa_addr)->sin_addr;
        const char *name = i->ifa_name;
        int rank = pinned ? ip->s_addr == requested.s_addr :
                   !strncmp(name, "usb", 3) || !strncmp(name, "rndis", 5) ? 2 :
                   !strncmp(name, "eth", 3) || !strncmp(name, "en", 2) ? 1 : 0;
        if (rank <= best)
            continue;
        // USB can re-enumerate between polls with the same name and IPv4 address.
        unsigned current = if_nametoindex(name);
        if (current && inet_ntop(AF_INET, ip, out, capacity)) {
            index = current;
            best = rank;
        }
    }
    freeifaddrs(interfaces);
    return index;
}

int qn_wired_address(char *out, int capacity)
{
    return qn_wired_interface(NULL, out, capacity) != 0;
}
