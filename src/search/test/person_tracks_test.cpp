#include "../src/person_tracks.hpp"
#include <cassert>
#include <iostream>

int main()
{
    constexpr double radius = 0.6;
    std::int64_t latest = std::numeric_limits<std::int64_t>::min();
    assert(acceptTrackFrame(10, latest));
    assert(!acceptTrackFrame(10, latest));
    assert(!acceptTrackFrame(9, latest));
    assert(acceptTrackFrame(11, latest));

    std::vector<PersonTrack> tracks;
    int next_id = 1;
    addTrackObservation(tracks, next_id, radius, 0.0, 0.0, 1);
    addTrackObservation(tracks, next_id, radius, 0.8, 0.0, 2);
    mergeCloseTracks(tracks, radius);
    assert(tracks.size() == 2);
    addTrackObservation(tracks, next_id, radius, 0.41, 0.0, 3);
    mergeCloseTracks(tracks, radius);
    addTrackObservation(tracks, next_id, radius, 0.41, 0.0, 4);
    mergeCloseTracks(tracks, radius);
    assert(tracks.size() == 1);
    assert(tracks[0].count == 4);
    addTrackObservation(tracks, next_id, radius, 0.2, 0.0, 5);
    mergeCloseTracks(tracks, radius);
    assert(tracks[0].count == 5);

    tracks.clear();
    addTrackObservation(tracks, next_id, radius, 1.29, -0.95, 20);
    addTrackObservation(tracks, next_id, radius, 1.60, -0.78, 20);
    assert(tracks.size() == 2);
    mergeCloseTracks(tracks, radius);
    assert(tracks.size() == 1);
    assert(tracks[0].count == 1);
    addTrackObservation(tracks, next_id, radius, -12.02, 15.16, 21);
    mergeCloseTracks(tracks, radius);
    assert(tracks.size() == 2);

    std::cout << "Track regression tests passed\n";
}
