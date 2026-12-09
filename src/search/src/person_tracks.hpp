#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <set>
#include <vector>

struct PersonTrack
{
    int id;
    double x;
    double y;
    int count;
    std::int64_t last_seen;
    std::set<std::int64_t> observation_stamps;
};

inline bool acceptTrackFrame(std::int64_t stamp, std::int64_t &last_processed_stamp)
{
    if (stamp <= last_processed_stamp)
        return false;
    last_processed_stamp = stamp;
    return true;
}

inline void addTrackObservation(std::vector<PersonTrack> &tracks, int &next_id,
                                double merge_distance, double x, double y,
                                std::int64_t stamp)
{
    int closest = -1;
    double nearest = merge_distance;
    for (std::size_t i = 0; i < tracks.size(); ++i)
    {
        const auto &track = tracks[i];
        if (track.last_seen == stamp)
            continue;

        double dist = std::hypot(x - track.x, y - track.y);
        if (dist <= merge_distance && (closest < 0 || dist < nearest))
        {
            nearest = dist;
            closest = static_cast<int>(i);
        }
    }

    if (closest < 0)
    {
        tracks.push_back({next_id++, x, y, 1, stamp, {stamp}});
        return;
    }

    auto &track = tracks[closest];
    if (!track.observation_stamps.insert(stamp).second)
        return;
    double weight = 1.0 / std::min(track.count + 1, 20);
    track.x += weight * (x - track.x);
    track.y += weight * (y - track.y);
    track.count = static_cast<int>(track.observation_stamps.size());
    track.last_seen = stamp;
}

inline void mergeCloseTracks(std::vector<PersonTrack> &tracks, double merge_distance)
{
    for (;;)
    {
        std::size_t a = tracks.size();
        std::size_t b = tracks.size();
        double nearest = merge_distance;

        for (std::size_t i = 0; i < tracks.size(); ++i)
            for (std::size_t j = i + 1; j < tracks.size(); ++j)
            {
                double distance = std::hypot(tracks[i].x - tracks[j].x,
                                             tracks[i].y - tracks[j].y);
                if (distance <= merge_distance && (a == tracks.size() || distance < nearest))
                {
                    a = i;
                    b = j;
                    nearest = distance;
                }
            }

        if (a == tracks.size())
            return;

        if (tracks[b].count > tracks[a].count ||
            (tracks[b].count == tracks[a].count && tracks[b].id < tracks[a].id))
            std::swap(a, b);

        auto &keep = tracks[a];
        const auto &other = tracks[b];
        double weight = static_cast<double>(other.count) /
                        (static_cast<double>(keep.count) + other.count);
        keep.x += weight * (other.x - keep.x);
        keep.y += weight * (other.y - keep.y);
        keep.last_seen = std::max(keep.last_seen, other.last_seen);
        keep.observation_stamps.insert(other.observation_stamps.begin(),
                                       other.observation_stamps.end());
        keep.count = static_cast<int>(keep.observation_stamps.size());
        tracks.erase(tracks.begin() + b);
    }
}
