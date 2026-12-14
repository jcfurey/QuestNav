// DDS records receipt on its reader thread. Unity owns the fit and handles replies in LateUpdate.
#include "clock_align.h"
#include "publisher.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <mutex>
#include <cmath>
#include <nlohmann/json.hpp>
#include <string>
#include <time.h>

namespace {
using json = nlohmann::json;
constexpr int64_t second = 1000000000;
constexpr int64_t max_age = 5 * second;
std::string session, owner;
int64_t ref_raw, ref_robot, last_raw, last_stamp, last_query;
double skew;

struct Probe {
    std::string text;
    int64_t received, wall;
};
std::mutex probe_mutex;
std::atomic<bool> has_probe{false};
Probe pending;
bool record_samples;
struct SamplePair { int64_t raw, stamp; };
std::array<SamplePair, 256> samples;
size_t sample_count;
unsigned dropped;

int64_t now_ns(clockid_t clock = CLOCK_BOOTTIME)
{
    timespec ts;
    clock_gettime(clock, &ts);
    return ts.tv_sec * second + ts.tv_nsec;
}

bool fresh(int64_t raw)
{
    return ref_raw > 0 && raw >= ref_raw && raw - ref_raw < max_age;
}

void invalidate()
{
    ref_raw = ref_robot = last_raw = last_stamp = 0;
    skew = 0;
}
} // namespace

int qn_clock_open(const char *topic, const char *id)
{
    if (!id || !*id || qn_clock_endpoints(topic) != 0)
        return -1;
    session = id;
    return 0;
}

void qn_clock_close()
{
    has_probe.store(false);
    record_samples = false;
    sample_count = dropped = 0;
    session.clear();
    owner.clear();
    last_query = 0;
    invalidate();
}

double qn_sample_seconds() { return now_ns() / 1e9; }

int qn_clock_ready() { return session.empty() || fresh(now_ns()); }

void qn_clock_received(const char *text)
{
    // Take both timestamps before waiting on Unity or doing any JSON work.
    const int64_t received = now_ns(), wall = now_ns(CLOCK_REALTIME);
    std::lock_guard<std::mutex> lock(probe_mutex);
    pending = {text, received, wall};
    has_probe.store(true);
}

void qn_clock_tick()
{
    if (session.empty() || !has_probe.load())
        return;
    Probe probe;
    {
        std::lock_guard<std::mutex> lock(probe_mutex);
        probe = std::move(pending);
        has_probe.store(false);
    }
    const int64_t t2 = probe.received;
    try {
        auto q = json::parse(probe.text);
        auto source = q.at("owner").get<std::string>();
        auto t1 = q.at("t1").get<int64_t>();
        if (source.size() != 32 || (source == owner && t1 <= last_query))
            return;
        if (source != owner || !fresh(t2))
            invalidate();
        owner = source;
        last_query = t1;
        const auto &model = q.at("model");
        if (model.is_null() || q.at("session") != session) {
            invalidate();
        } else {
            auto raw = model.at("raw").get<int64_t>();
            auto robot = model.at("robot").get<int64_t>();
            auto rate = model.at("skew").get<double>();
            if (raw > 0 && raw <= t2 && t2 - raw < max_age &&
                robot > max_age && robot < INT32_MAX * second - max_age &&
                std::isfinite(rate) && std::abs(rate) <= 0.001) {
                ref_raw = raw;
                ref_robot = robot;
                skew = rate;
            } else {
                invalidate();
            }
        }
        json reply = {{"owner", owner}, {"session", session}, {"t1", t1}, {"t2", t2},
                      {"headset_wall_ns", probe.wall}};
        if (record_samples) {
            // Delta pairs keep the optional trace small. The first pair is absolute.
            auto trace = json::array();
            SamplePair previous{};
            for (size_t i = 0; i < sample_count; ++i) {
                trace.push_back({samples[i].raw - previous.raw, samples[i].stamp - previous.stamp});
                previous = samples[i];
            }
            reply["samples_ns"] = std::move(trace);
            reply["samples_dropped"] = dropped;
        }
        sample_count = dropped = 0;
        record_samples = q.value("record_samples", false);
        // The Unity thread may have been paused since the reader recorded t2.
        const int64_t t3 = now_ns();
        const bool applied = fresh(t3);
        if (!applied)
            invalidate();
        reply["applied"] = applied;
        reply["sample_raw_ns"] = last_raw;
        reply["sample_stamp_ns"] = last_stamp;
        reply["t3"] = t3;
        qn_clock_send(reply.dump().c_str());
    } catch (const json::exception &) {
        // An incomplete or incompatible probe cannot update a clock fit.
    }
}

int64_t qn_clock_stamp(int64_t raw)
{
    if (session.empty())
        return -1;
    if (!fresh(raw) || !fresh(now_ns())) {
        invalidate();
        return 0;
    }
    const int64_t delta = raw - ref_raw;
    int64_t stamp = ref_robot + delta + std::llround(delta * skew);
    if (last_raw) {
        const int64_t dt = raw - last_raw;
        if (dt <= 0)
            return 0;
        const int64_t predicted = last_stamp + dt;
        const int64_t limit = dt / 1000;
        stamp = predicted + std::max(-limit, std::min(limit, stamp - predicted));
    }
    if (record_samples) {
        if (sample_count < samples.size())
            samples[sample_count++] = {raw, stamp};
        else
            ++dropped;
    }
    last_stamp = stamp;
    last_raw = raw;
    return stamp;
}
