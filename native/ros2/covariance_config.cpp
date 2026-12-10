// Process the retained ROS parameter snapshot off the per-pose path.
#include "publisher.h"
#include <nlohmann/json.hpp>

namespace
{
bool diagonal(const nlohmann::json &array, double (&values)[6])
{
    if (!array.is_array() || array.size() != 6)
        return false;
    for (int i = 0; i < 6; i++) {
        if (!array[i].is_number())
            return false;
        values[i] = array[i].get<double>();
    }
    return true;
}
} // namespace

int qn_poll_control()
{
    char buffer[2048];
    if (!qn_take_control(buffer, sizeof(buffer)))
        return 0;
    try {
        auto config = nlohmann::json::parse(buffer);
        auto mode = config.at("mode").get<std::string>();
        if (mode == "headset") {
            qn_restore_model();
            return 1;
        }
        double pose[6], twist[6];
        if ((mode != "adaptive" && mode != "fixed") || !diagonal(config.at("poseVariance"), pose) ||
            !diagonal(config.at("twistVariance"), twist) ||
            qn_set_model(mode == "adaptive", pose, twist) < 0)
            return -1;
        return 1;
    } catch (const nlohmann::json::exception &) {
        return -1;
    }
}
