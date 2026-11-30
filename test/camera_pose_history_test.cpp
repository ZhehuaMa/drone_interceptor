#include <cmath>
#include <limits>
#include <stdexcept>
#include <optional>

#include "../src/camera_pose_history.h"

void require(bool condition)
{
    if (!condition)
        throw std::runtime_error("camera pose timestamp regression");
}

int main()
{
    CameraPoseHistory history;
    const Eigen::Quaterniond first = Eigen::Quaterniond::Identity();
    const Eigen::Quaterniond second(Eigen::AngleAxisd(.6, Eigen::Vector3d::UnitY()));
    require(!history.at(1));
    require(history.add(1, first));
    require(history.add(1.1, second));
    require(!history.add(1.1, first));
    require(!history.add(.9, first));
    require(!history.add(2, Eigen::Quaterniond(0, 0, 0, 0)));
    require(!history.add(std::numeric_limits<double>::quiet_NaN(), first));
    require(history.at(1)->angularDistance(first) < 1e-10);
    require(history.at(1.1)->angularDistance(second) < 1e-10);
    require(history.at(1.05)->angularDistance(first.slerp(.5, second)) < 1e-10);
    require(!history.at(.99));
    // Zero-order hold for a detection a few ms NEWER than the newest sample (delivery race
    // between the gimbal and detector streams): hold the newest pose instead of dropping the frame.
    require(history.at(1.11)->angularDistance(second) < 1e-10);
    require(!history.at(1.2));   // 100 ms ahead of the newest sample: outside the hold margin
    require(!history.at(std::numeric_limits<double>::quiet_NaN()));

    const Eigen::Vector3d fixed_target(100, 0, 20);
    const Eigen::Vector3d measured_ray = first.conjugate() * fixed_target.normalized();
    require(((*history.at(1)) * measured_ray - fixed_target.normalized()).norm() < 1e-10);
    require((second * measured_ray - fixed_target.normalized()).norm() > .5);

    require(history.add(2, first));
    require(!history.at(1.5));
    for (int i = 1; i <= 100; ++i)
        require(history.add(2 + .01 * i, first));
    require(!history.at(2));
    require(history.at(3).has_value());

    // A box is de-rotated with the stream at the box's stamp - no tracker publishes a camera
    // pose with its boxes. Between two samples that is the slerp of the two; the first sample
    // after the box is still to arrive, so only what is known may be used.
    {
        CameraPoseHistory stream;
        const Eigen::Quaterniond a(Eigen::AngleAxisd(.2, Eigen::Vector3d::UnitY()));
        const Eigen::Quaterniond b(Eigen::AngleAxisd(.9, Eigen::Vector3d::UnitY()));
        require(stream.add(1, a));
        require(stream.at(1.01)->angularDistance(a) < 1e-12);                // the sample after the box has not arrived yet: the newest pose stands in
        require(stream.add(1.05, b));
        require(stream.at(1.01)->angularDistance(a.slerp(.2, b)) < 1e-12);   // now the slerp of the two
        require(stream.at(1.05)->angularDistance(b) < 1e-12);
        require(stream.at(1.06)->angularDistance(b) < 1e-12);                // the hold margin
        require(stream.at(1.5) == std::nullopt);
        // the de-rotation is exact: a target fixed in the world seen by a camera at that pose
        const Eigen::Vector3d fixed_target(100, 0, 20);
        const Eigen::Vector3d ray = a.conjugate() * fixed_target.normalized();
        require(((*stream.at(1)) * ray - fixed_target.normalized()).norm() < 1e-10);
    }
    return 0;
}
