#include "slamcar/simulation.hpp"
#include "slamcar/step_projection.hpp"
#include "slamcar/step_search.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <utility>

namespace {
using namespace slamcar;

constexpr GridSpec spec{80, 60, 0.05, {-2.0, -1.5}};
constexpr std::size_t cells = static_cast<std::size_t>(spec.width) * spec.height;

void check(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

TimedPose timed(Pose2 pose, double time) {
    return {pose, static_cast<std::int64_t>(time * 1e9)};
}

void cycleTest() {
    StepSearch search(spec);
    search.setKnownMap(std::vector<Occupancy>(cells, Occupancy::Free));
    const Point3 old_obstacle{1.5, 0.9, -0.10};
    const Point3 new_obstacle{1.5, -0.9, 0.10};
    const auto old_cell = search.map().cellAt({old_obstacle.x, old_obstacle.y}).value();
    const auto new_cell = search.map().cellAt({new_obstacle.x, new_obstacle.y}).value();
    Pose2 pose{{0.05, 0.05}, 3.10};
    const Point2 start = pose.position;
    Velocity command{};
    bool followed = false;
    std::size_t planned_revision = 0;
    const double dt = 0.04;

    for (int i = 0; i < 3000; ++i) {
        const double now = dt * i;
        pose = advancePose(pose, command, dt);
        command = search.tick(now, timed(pose, now));
        if (search.phase() == StepPhase::Following) {
            check(search.snapshotCount() == 1, "the first route needs an accepted scan");
            if (!followed) planned_revision = search.map().revision();
            followed = true;
            check(planned_revision == search.map().revision(), "map must stay fixed while driving");
            check(!search.canCacheSnapshot(timed(pose, now).stamp_ns), "driving must ignore clouds");
            check(!search.acceptSnapshot(timed(pose, now).stamp_ns, std::vector<bool>(cells, true), timed(pose, now)),
                  "a cloud must not change the map during driving");
        }
        if (search.phase() != StepPhase::WaitingForSnapshot) continue;
        check(command.linear == 0 && command.angular == 0, "waiting for a snapshot must hold zero speed");
        check(!search.acceptSnapshot(timed(pose, now - 5).stamp_ns, std::vector<bool>(cells, true), timed(pose, now)),
              "an older cloud must not satisfy a completed scan");
        std::vector<bool> marks(cells);
        check(!markSnapshotPoint(search.map(), {0.4, 0.4, 0.11}, marks), "outside the fixed height band");
        const auto hit = search.snapshotCount() == 0 ? old_obstacle : new_obstacle;
        check(markSnapshotPoint(search.map(), hit, marks), "within the fixed height band");
        check(search.acceptSnapshot(timed(pose, now).stamp_ns, std::move(marks), timed(pose, now)),
              "a new stopped snapshot should be accepted");
        if (search.snapshotCount() == 1) {
            check(std::hypot(pose.position.x - start.x, pose.position.y - start.y) < 1e-5,
                  "initial scan must rotate in place");
            check(search.map().at(old_cell) == Occupancy::Occupied, "projection must mark the cell");
        } else {
            check(followed && std::hypot(pose.position.x - start.x, pose.position.y - start.y) > 0.10,
                  "second scan must follow a complete movement segment");
            check(search.map().at(old_cell) == Occupancy::Free &&
                  search.map().at(new_cell) == Occupancy::Occupied, "the new snapshot replaces the obstacle layer");
            return;
        }
    }
    throw std::runtime_error("The second scan did not complete");
}

void stopTest() {
    StepConfig config;
    config.settle_seconds = 0.10;
    config.observation_timeout = 0.30;
    config.snapshot_timeout = 0.30;
    StepSearch no_rotation(spec, config);
    const Pose2 still{};
    no_rotation.tick(0, timed(still, 0));
    check(no_rotation.tick(0.11, timed(still, 0.11)).angular > 0, "scan should begin");
    check(no_rotation.tick(0.50, timed(still, 0.50)).angular == 0 &&
          no_rotation.phase() == StepPhase::ScanTimeout, "rotation timeout must command zero speed");

    config.observation_timeout = 3.0;
    StepSearch no_snapshot(spec, config);
    no_snapshot.tick(0, timed(still, 0));
    no_snapshot.tick(0.11, timed(still, 0.11));
    for (int i = 1; i <= 8; ++i) {
        no_snapshot.tick(0.11 + 0.1 * i, timed({{}, std::remainder(i * 0.79, 6.283185307179586)}, 0.11 + 0.1 * i));
    }
    no_snapshot.tick(1.10, timed(still, 1.10));
    check(no_snapshot.phase() == StepPhase::WaitingForSnapshot, "one full turn should request a snapshot");
    check(no_snapshot.tick(1.50, timed(still, 1.50)).linear == 0 &&
          no_snapshot.phase() == StepPhase::SnapshotTimeout, "missing clouds must keep the robot stopped");

    StepSearch no_pose(spec, config);
    no_pose.tick(0, timed(still, 0));
    no_pose.tick(0.11, timed(still, 0.11));
    check(no_pose.tick(0.20, std::nullopt).angular == 0 &&
          no_pose.phase() == StepPhase::WaitingForPose, "stale pose must stop rotation");
}

void targetTest() {
    StepSearch search(spec);
    search.setKnownMap(std::vector<Occupancy>(cells, Occupancy::Free));
    const Point3 target{0.90, -0.25, 0.75};
    const auto target_cell = search.map().cellAt({target.x, target.y}).value();
    Pose2 pose{{0.05, 0.05}, 0.0};
    Velocity command{};
    bool received = false;
    std::size_t revision = 0;
    const double dt = 0.04;
    for (int i = 0; i < 1500; ++i) {
        const double now = i * dt;
        pose = advancePose(pose, command, dt);
        command = search.tick(now, timed(pose, now));
        if (search.phase() == StepPhase::WaitingForSnapshot) {
            std::vector<bool> marks(cells);
            markSnapshotPoint(search.map(), {target.x, target.y, 0.0}, marks);
            check(search.acceptSnapshot(timed(pose, now).stamp_ns, std::move(marks), timed(pose, now)),
                  "target test needs a stopped snapshot");
        }
        if (!received && search.phase() == StepPhase::Following) {
            check(!search.setTarget({target.x, target.y, std::numeric_limits<double>::quiet_NaN()}, now) &&
                  !search.setTarget({99.0, target.y, target.z}, now), "invalid targets must be ignored");
            revision = search.map().revision();
            check(search.setTarget(target, now), "a target above the obstacle slice must still be accepted");
            check(search.target()->x == target.x && search.target()->y == target.y &&
                  !search.setTarget({1.0, 1.0, 0.2}, now), "the first confirmed target must stay fixed");
            command = search.tick(now + dt / 2, timed(pose, now + dt / 2));
            check(search.phase() == StepPhase::StoppingForTarget && command.linear == 0 && command.angular == 0,
                  "the exploration route must stop before planning toward the target");
            received = true;
        }
        if (received) {
            check(search.snapshotCount() == 1 && search.map().revision() == revision &&
                  search.map().at(target_cell) == Occupancy::Occupied, "target handling must preserve the frozen map");
        }
        if (search.phase() == StepPhase::Arrived) {
            const auto distance = std::hypot(pose.position.x - target.x, pose.position.y - target.y);
            check(distance >= 0.40 && distance <= 0.50 && command.linear == 0 && command.angular == 0,
                  "the car must stop at a reachable point beside the target");
            return;
        }
    }
    throw std::runtime_error("The target approach did not complete");
}
}  // namespace

int main() {
    try {
        cycleTest();
        stopTest();
        targetTest();
        std::cout << "Scan cycles, fixed slice, stop conditions and target approach passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
