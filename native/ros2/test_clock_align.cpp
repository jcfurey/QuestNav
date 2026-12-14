// Exercise the real listener, Unity tick and sample stamping without a network or sleeps.
#include "clock_align.h"
#include "publisher.h"
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <time.h>

namespace {
using json = nlohmann::json;
constexpr int64_t second = 1000000000;
constexpr int64_t epoch = 1790000000 * second;
int64_t boot = 100 * second;
json reply;

void check(bool condition, const char *message)
{
    if (!condition)
        throw std::runtime_error(message);
}

void probe(int64_t anchor, int64_t processing_delay = 0)
{
    json request = {{"owner", std::string(32, 'a')}, {"session", "test"}, {"t1", epoch + boot},
                    {"record_samples", true}, {"model", nullptr}};
    if (anchor)
        request["model"] = {{"raw", anchor}, {"robot", epoch + anchor}, {"skew", 0.0}};
    reply = nullptr;
    qn_clock_received(request.dump().c_str());
    boot += processing_delay;
    qn_clock_tick();
    check(reply.at("t3") == boot, "missing or mistimed reply");
}
} // namespace

extern "C" int __real_clock_gettime(clockid_t, timespec *);
extern "C" int __wrap_clock_gettime(clockid_t id, timespec *out)
{
    if (id != CLOCK_BOOTTIME)
        return __real_clock_gettime(id, out);
    out->tv_sec = boot / second;
    out->tv_nsec = boot % second;
    return 0;
}

int qn_clock_endpoints(const char *) { return 0; }
void qn_clock_send(const char *text) { reply = json::parse(text); }

int main()
{
    check(qn_clock_open("/test", "test") == 0, "open failed");
    check(!qn_clock_ready() && qn_clock_stamp(boot) == 0, "published without a fit");
    const auto anchor = boot;
    probe(anchor);
    check(qn_clock_ready() && qn_clock_stamp(boot) == epoch + boot, "fresh fit rejected");
    boot += 4 * second;
    probe(anchor);
    check(reply.at("applied") && reply.at("samples_ns").size() == 1, "lost fresh trace");
    boot = anchor + 5 * second - 1;
    check(qn_clock_stamp(boot) == epoch + boot, "early expiry");
    // Fresh on receipt, expired when Unity handles the pending probe.
    probe(anchor, 1);
    check(!reply.at("applied") && reply.at("sample_stamp_ns") == 0, "reported expired fit");
    check(!qn_clock_ready() && qn_clock_stamp(boot) == 0, "published at expiry");
    ++boot;
    probe(anchor);
    check(!reply.at("applied") && !qn_clock_ready(), "old anchor renewed by another probe");
    ++boot;
    probe(boot);
    check(qn_clock_stamp(boot) == epoch + boot, "failed to reacquire");
    boot += 5 * second;
    check(qn_clock_stamp(boot - 1) == 0, "published a delayed sample after expiry");
    probe(boot);
    check(qn_clock_ready(), "fresh fit missing");
    ++boot;
    probe(0);
    check(!qn_clock_ready() && qn_clock_stamp(boot) == 0, "ignored withdrawn model");
    qn_clock_close();
    return 0;
}
