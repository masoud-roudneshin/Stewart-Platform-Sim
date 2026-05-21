#include <iostream>
#include <iomanip>   // for std::setprecision, std::fixed, std::setw
#include <array>
#include "platform/SafetyMonitor.h"
#include "math/Math.h"   // for PI
#include <iostream>   // std::cout, std::cerr
#include <iomanip>    // std::setprecision, std::fixed, std::setw

int main()
{
    PlatformGeometry geom(1.0, 0.5, 5.0 * PI / 180.0, 5.0 * PI / 180.0);

    StewartPlatform platform(geom, 0.8, 0.6, 500.0, 10.0, 0.707, 0.0001);

    // Move platform into SafetyMonitor — platform no longer accessible directly
    SafetyMonitor monitor(std::move(platform));

    monitor.print_state();
    std::cout << "mid_heave = " << monitor.get_mid_heave() << " m\n\n";

    // Test 1 — normal pose command
    Pose6DoF target;
    target.z = 0.05;
    target.roll = 0.1;

    try { monitor.set_pose(target); }
    catch (const std::exception& e)
    {
        std::cout << "Pose error: " << e.what() << "\n";
        return 1;
    }

    // Test 2 — control loop with safety monitoring
    for (int step = 0; step <= 20000; step++)
    {
        monitor.update(0.0001);

        if (step % 1000 == 0)
        {
            monitor.print_state();
            for (int i = 0; i < 6; i++)
            {
                const ActuatorState& a = monitor.get_actuator(i);
                std::cout << "  L" << i << ":"
                    << std::fixed << std::setprecision(4)
                    << a.get_stroke()
                    << "(tgt=" << a.get_target_stroke() << ")";
            }
            std::cout << "\n";
        }
    }

    // Test 3 — emergency stop
    std::cout << "\nTriggering ESTOP...\n";
    monitor.estop();
    monitor.print_state();

    // Test 4 — command after ESTOP should be blocked
    try { monitor.set_pose(target); }
    catch (const std::exception& e)
    {
        std::cout << "Correctly blocked: " << e.what() << "\n";
    }

    // Test 5 — reset
    monitor.reset();
    monitor.print_state();

    return 0;
}