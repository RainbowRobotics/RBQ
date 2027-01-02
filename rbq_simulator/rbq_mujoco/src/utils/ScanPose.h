#pragma once

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <vector>

#include <mujoco/mujoco.h>

// The robot pose both lidars cast one 10 Hz period from, and the moment it was taken — the stamp of both clouds.
// While each lidar thread copied its own pose and stamped its cloud after the raycast, a loaded server (server-9, load 26)
// put the two clouds of a pair 19 ms apart (median, up to 50). SLAM lays a pair over each other as one instant, so the
// walls of a map drawn while turning came out 0.1 m thick (slam-turn-map).
class ScanPose
{
public:
    // Puts the pose of `period` into d and returns its stamp (ns, system clock). The first lidar to ask for a period
    // takes the pose from `live`; the other one gets that same pose. The caller holds the sim mutex.
    int64_t get(const mjModel *m, const mjData *live, long long period, mjData *d)
    {
        if (m != model_ || period != period_) {
            model_  = m;
            period_ = period;
            stamp_  = std::chrono::duration_cast<std::chrono::nanoseconds>(
                          std::chrono::system_clock::now().time_since_epoch()).count();
            qpos_.assign(live->qpos, live->qpos + m->nq);
            mocapPos_.assign(live->mocap_pos, live->mocap_pos + 3 * m->nmocap);
            mocapQuat_.assign(live->mocap_quat, live->mocap_quat + 4 * m->nmocap);
        }
        std::copy(qpos_.begin(), qpos_.end(), d->qpos);
        std::copy(mocapPos_.begin(), mocapPos_.end(), d->mocap_pos);
        std::copy(mocapQuat_.begin(), mocapQuat_.end(), d->mocap_quat);
        return stamp_;
    }

private:
    const mjModel      *model_  = nullptr;
    long long           period_ = 0;
    int64_t             stamp_  = 0;
    std::vector<mjtNum> qpos_, mocapPos_, mocapQuat_;
};
