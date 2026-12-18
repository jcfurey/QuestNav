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

json query(int64_t anchor)
{
    json request = {{"owner", std::string(32, 'a')}, {"session", "test"}, {"t1", epoch + boot},
                    {"record_samples", true}, {"model", nullptr}};
    if (anchor)
        request["model"] = {{"raw", anchor}, {"robot", epoch + anchor}, {"skew", 0.0}};
    return request;
}

void send(const json &request, int64_t processing_delay = 0)
{
    reply = nullptr;
    qn_clock_received(request.dump().c_str());
    boot += processing_delay;
    qn_clock_tick();
}

void probe(int64_t anchor, int64_t processing_delay = 0)
{
    send(query(anchor), processing_delay);
    check(reply.at("t3") == boot, "missing or mistimed reply");
}

void invalid_probes()
{
    auto valid = query(boot);
    auto broken = valid;
    broken["record_samples"] = "true";
    send(broken);
    check(reply.is_null() && !qn_clock_ready(), "malformed probe installed a fit");
    send(valid);
    check(reply.at("applied") && qn_clock_stamp(boot) == epoch + boot, "valid retry was ignored");
    ++boot;
    valid = query(boot);
    for (const auto &bad : {json(-1), json(UINT64_MAX), json(1e30), json(0.5), json(true)}) {
        for (const auto &key : {"/t1", "/model/raw", "/model/robot"}) {
            broken = valid;
            broken[json::json_pointer(key)] = bad;
            send(broken);
            check(reply.is_null() && qn_clock_ready(), "invalid timestamp changed fit");
        }
    }
    broken = valid;
    broken["owner"] = std::string(32, 'b');
    broken["model"].erase("skew");
    send(broken);
    check(reply.is_null() && qn_clock_ready(), "incomplete model withdrew a good fit");
    for (const auto &bad : {json(false), json("0"), json(0.002)}) {
        broken = valid;
        broken["model"]["skew"] = bad;
        send(broken);
        check(reply.is_null() && qn_clock_ready(), "invalid skew changed fit");
    }
    broken = valid;
    broken["session"] = "previous";
    send(broken);
    check(!reply.at("applied") && reply.at("session") == "test" && qn_clock_ready(),
          "stale session did not rediscover the headset without changing the current fit");
    send(valid);
    check(reply.at("applied") && reply.at("samples_ns").size() == 1, "trace lost before retry");
    send(query(0));
    check(reply.is_null() && qn_clock_ready(), "duplicate query withdrew fit");
    ++boot;
    auto restart = query(0);
    restart["owner"] = std::string(32, 'b');
    restart["session"] = "";
    send(restart);
    check(!reply.at("applied") && !qn_clock_ready(), "new clock owner inherited a fit");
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
    invalid_probes();
    ++boot;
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
