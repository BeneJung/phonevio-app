// reference_report.h
// One line of statistics at the end of each reference run.
//
// Added to the copies of ORB-SLAM3's example programs in this folder, called once right
// after SLAM.Shutdown(). Prints the maps in the atlas (all, and those that still hold
// keyframes), the keyframes per map and the tracking time per frame, in a form that
// run.sh and score.py read ("REFSTATS key=value ...").
#pragma once
#include <algorithm>
#include <cstdio>
#include <string>
#include <vector>

#include <System.h>
#include <Atlas.h>

template <typename T>
static void reference_report(ORB_SLAM3::System& SLAM, const std::vector<T>& timesTrack)
{
    std::vector<ORB_SLAM3::Map*> maps = SLAM.GetAtlas()->GetAllMaps();
    int nonEmpty = 0;
    size_t biggest = 0;
    std::string perMap;
    for (ORB_SLAM3::Map* m : maps)
    {
        size_t n = m->GetAllKeyFrames().size();
        if (n > 0) ++nonEmpty;
        biggest = std::max(biggest, n);
        perMap += (perMap.empty() ? "" : ",") + std::to_string(n);
    }
    std::vector<double> t(timesTrack.begin(), timesTrack.end());
    t.erase(std::remove_if(t.begin(), t.end(), [](double x) { return x <= 0; }), t.end());
    std::sort(t.begin(), t.end());
    double mean = 0;
    for (double x : t) mean += x;
    if (!t.empty()) mean /= t.size();
    std::printf("\nREFSTATS maps_total=%zu maps=%d kf_biggest=%zu kf_per_map=%s frames_timed=%zu "
                "track_median_ms=%.2f track_mean_ms=%.2f track_max_ms=%.2f\n",
                maps.size(), nonEmpty, biggest, perMap.c_str(), t.size(),
                t.empty() ? 0.0 : 1000 * t[t.size() / 2], 1000 * mean, t.empty() ? 0.0 : 1000 * t.back());
    std::fflush(stdout);
}
