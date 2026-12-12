// Replay pypilot/pypilot#367 through the software IMU without setting the clock.
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>
#include <vector>

#include "RTIMUSettings.h"
#include "IMUDrivers/RTIMUNull.h"

enum Stream { Still, Turn, Recording };

struct Sample {
    int64_t us;
    float ax, ay, az, mx, my, mz, gx, gy, gz;
};

static void feed(RTIMUNull& imu, const Sample& s, int64_t timestamp)
{
    imu.setExtIMUData(s.gx, s.gy, s.gz, s.ax, s.ay, s.az, s.mx, s.my, s.mz, timestamp);
}

static bool samePose(const RTIMU_DATA& a, const RTIMU_DATA& b)
{
    if (!a.fusionPoseValid || !b.fusionPoseValid || !a.fusionQPoseValid || !b.fusionQPoseValid)
        return false;
    for (int i = 0; i < 3; ++i) {
        double delta = a.fusionPose.data(i) - b.fusionPose.data(i);
        if (!std::isfinite(delta) || std::abs(std::remainder(delta, 2 * RTMATH_PI)) > 1e-6)
            return false;
    }
    for (int i = 0; i < 4; ++i)
        if (!std::isfinite(a.fusionQPose.data(i)) || !std::isfinite(b.fusionQPose.data(i)))
            return false;
    return true;
}

// The reference omits a discontinuous sample entirely. Both streams must then
// track the same turn, starting with the very next normal sample interval.
static bool replay(RTIMUSettings& settings, const std::vector<Sample>& rows,
                   Stream stream, int64_t gap, bool skip)
{
    RTIMUNull actual(&settings), reference(&settings);
    const bool compass = stream != Recording &&
        (settings.m_fusionType == RTFUSION_TYPE_KALMANSTATE4 ||
         settings.m_fusionType == RTFUSION_TYPE_RTQF);
    RTIMU_DATA initial = {};
    initial.accelValid = initial.gyroValid = initial.compassValid = true;
    for (RTIMUNull *imu : {&actual, &reference}) {
        imu->setIMUData(initial);
        imu->setCompassEnable(compass);
        if (!imu->IMUInit())
            return false;
    }

    const size_t step = rows.size() / 2;
    int64_t actualTime = 1700000000000000LL, referenceTime = actualTime;
    RTIMU_DATA before = {};
    for (size_t i = 0; i < rows.size(); ++i) {
        const int64_t dt = i ? rows[i].us - rows[i - 1].us : 0;
        if (i == step)
            before = actual.getIMUData();
        actualTime += i == step ? gap : dt;
        feed(actual, rows[i], actualTime);
        if (i != step || !skip) {
            referenceTime += i == step ? gap : dt;
            feed(reference, rows[i], referenceTime);
        }
        if (!samePose(actual.getIMUData(), reference.getIMUData()))
            return false;
        // Exactly one second must still integrate the moving recording.
        if (i == step && stream == Recording && !skip && samePose(before, actual.getIMUData()))
            return false;
    }
    return stream == Still || !samePose(before, actual.getIMUData());
}

int main(int argc, char **argv)
{
    if (argc != 2)
        return 2;
    std::ifstream input(argv[1]);
    std::vector<Sample> samples[3];
    const char *names[] = {"still", "20Hz", "csv"};
    std::string line;
    while (std::getline(input, line)) {
        std::replace(line.begin(), line.end(), ',', ' ');
        std::istringstream row(line);
        Sample s;
        if (!(row >> s.us >> s.ax >> s.ay >> s.az >> s.mx >> s.my >> s.mz >> s.gx >> s.gy >> s.gz)) {
            std::cerr << "Invalid sample in " << argv[1] << "\n";
            return 2;
        }
        s.us *= 1000; // example_data.csv uses milliseconds
        samples[Recording].push_back(s);
    }
    if (input.bad() || samples[Recording].size() < 3) {
        std::cerr << "Cannot read replay data from " << argv[1] << "\n";
        return 2;
    }

    // 20 Hz, small residual rates at rest, then a turn at 0.1 rad/s.
    for (int i = 0; i < 200; ++i) {
        Sample s = {i * 50000, 0, 0, 1, 20, 0, 40, 0, 0, 0};
        samples[Still].push_back(s);
        s.gx = 0.0003f;
        s.gy = -0.0005f;
        s.gz = 0.0007f;
        if (i > 100) {
            const double yaw = (i - 100) * 0.005;
            s.gz = 0.1f;
            s.mx = 20 * std::cos(yaw);
            s.my = -20 * std::sin(yaw);
        }
        samples[Turn].push_back(s);
    }

    RTIMUSettings settings("FusionReplay");
    settings.setDefaults();
    int failures = 0, cases = 0;
    for (int type : {RTFUSION_TYPE_KALMANSTATE4, RTFUSION_TYPE_RTQF,
                     RTFUSION_TYPE_MADGWICK, RTFUSION_TYPE_MAHONY}) {
        settings.m_fusionType = type;
        auto check = [&](Stream stream, int64_t gap, bool skip) {
            ++cases;
            if (!replay(settings, samples[stream], stream, gap, skip)) {
                std::cerr << RTFusion::fusionName(type) << " " << names[stream]
                          << " failed at " << gap << " us\n";
                ++failures;
            }
        };
        check(Still, -950000, true);
        for (int gap : {-2950000, -950000, -400000, -1, 0, 1000001, 3050000})
            check(Turn, gap, true);
        check(Turn, 50000, false);
        check(Turn, 1000000, false);

        size_t mid = samples[Recording].size() / 2;
        int64_t dt = samples[Recording][mid].us - samples[Recording][mid - 1].us;
        check(Recording, dt, false);
        check(Recording, dt - 1000000, true);
        check(Recording, 0, true);
        check(Recording, 1000000, false);
        check(Recording, 1000001, true);
        check(Recording, 3050000, true);
    }
    std::cout << cases - failures << "/" << cases << " replay cases passed\n";
    return failures != 0;
}
