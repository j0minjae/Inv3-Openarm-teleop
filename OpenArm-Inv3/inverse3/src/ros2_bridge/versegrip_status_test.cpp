#include "inverse3/HardwareAPI.h"

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <string>
#include <thread>

namespace API = Haply::HardwareAPI;

std::atomic<bool> keep_running(true);

void signal_handler(int)
{
    keep_running = false;
}

int main(int argc, char** argv)
{
    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    std::string port = "/dev/versegrip_left";
    if (argc > 1) {
        port = argv[1];
    }

    std::printf("Opening VerseGrip port: %s\n", port.c_str());

    try {
        API::IO::SerialStream serial_stream(port.c_str());
        API::Devices::Handle handle(&serial_stream);

        while (keep_running) {
            API::Devices::Handle::VersegripStatusResponse data;
            data = handle.GetVersegripStatus();

            std::printf(
                "device_id=%u error_flag=%u hall=%u buttons=%u battery=%.3f "
                "quat_array=[%.6f %.6f %.6f %.6f] "
                "quat_struct=[x=%.6f y=%.6f z=%.6f w=%.6f]\n",
                static_cast<unsigned int>(data.device_id),
                static_cast<unsigned int>(data.error_flag),
                static_cast<unsigned int>(data.hall_effect_sensor_level),
                static_cast<unsigned int>(data.buttons),
                data.battery_level,
                data.quaternion[0],
                data.quaternion[1],
                data.quaternion[2],
                data.quaternion[3],
                data.q.x,
                data.q.y,
                data.q.z,
                data.q.w);

            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    } catch (const std::exception& e) {
        std::fprintf(stderr, "VerseGrip status test failed: %s\n", e.what());
        return 1;
    }

    return 0;
}
