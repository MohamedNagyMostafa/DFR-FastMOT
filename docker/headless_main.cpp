// Headless driver for DFR-FastMOT (replication helper, not part of upstream).
//
// Runs the same per-frame pipeline as src/main.cpp (pretrained 2D/3D detection
// loading -> 2D-IoU + 3D-KF association -> memory update -> Kalman filter ->
// KITTI-format output) but without the camera/LiDAR streamers, YOLO and the
// OpenCV/PCL viewers, so it needs no KITTI images or point clouds.
//
// Usage: dfr_headless <stream id, e.g. 0002> <det_2d dir> <det_3d dir>
// The number of frames is taken from the largest frame id in the detection
// files (trailing frames without detections produce no output in upstream).
// Detection and output paths inside Helper (src/util.cpp) are the upstream
// hard-coded ones; the Docker image maps them with symlinks.

#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <chrono>
#include <map>
#include "../src/datatype/data_structure.cpp"
#include "../src/memory_module/MemoryManagement.h"
#include "../src/association_module/ObjectAssociation.h"
#include "../src/tracking_module/KF_Tracking.h"
#include "../src/util.cpp"

static int lastFrameId(const std::string& path)
{
    std::ifstream in(path);
    std::string line;
    int maxId = -1;
    while (std::getline(in, line))
    {
        if (line.empty()) continue;
        std::istringstream rec(line);
        std::string field;
        std::getline(rec, field, ',');
        try { maxId = std::max(maxId, std::stoi(field)); }
        catch (const std::exception&) { /* skip malformed line */ }
    }
    return maxId;
}

int main(int argc, char** argv)
{
    if (argc < 4)
    {
        std::cerr << "usage: " << argv[0] << " <stream> <det_2d dir> <det_3d dir>" << std::endl;
        return 2;
    }
    const std::string stream = argv[1];
    const int nFrames = std::max(lastFrameId(std::string(argv[2]) + "/" + stream + ".txt"),
                                 lastFrameId(std::string(argv[3]) + "/" + stream + ".txt")) + 1;

    // Same settings as src/main.cpp
    const int FPS = 1000;
    const float ALPHA = 0.9, BETA = 0.9, GAMMA = 0.1, DELTA_T = 1. / FPS;

    auto* dataHolder = new DataFrame();
    MemoryManagement memoryManagement(true);
    KF_Tracking KF_tracker(ALPHA, BETA, GAMMA, DELTA_T);

    double sumMs = 0;
    long nDetections = 0;
    for (int streamId = 0; streamId < nFrames; streamId++)
    {
        Helper::addPretrainedDetection2D(streamId, dataHolder, stream);
        Helper::addPretrainedDetection3D(streamId, dataHolder, stream);
        nDetections += dataHolder->objects.size();

        auto t_start = std::chrono::high_resolution_clock::now();
        std::map<int, int> matches;
        ObjectAssociation::runAssociation(dataHolder->objects,
                                          memoryManagement.getSavedObjects(),
                                          matches,
                                          {ObjectAssociation::AssociationType::IMAGE_2D_ASSOCIATIONIoU,
                                           ObjectAssociation::AssociationType::LIDAR_3D_ASSOCIATION},
                                          {100, 10.},
                                          false);
        memoryManagement.updateAssociatedObjects(matches, dataHolder->objects);
        KF_tracker.run({KF_Tracking::Type::KALMAN_FILTER_2D, KF_Tracking::Type::KALMAN_FILTER_3D_LIDAR},
                       memoryManagement.getSavedObjects());
        auto t_end = std::chrono::high_resolution_clock::now();

        Helper::saveTrackingData(streamId, dataHolder->objects, stream);
        dataHolder->reset();
        memoryManagement.updateObjectStatus();
        sumMs += std::chrono::duration<double, std::milli>(t_end - t_start).count();
    }
    delete dataHolder;

    std::cerr << "[dfr] stream " << stream << " frames " << nFrames
              << " detections " << nDetections
              << " assoc+memory+KF time_ms " << sumMs << std::endl;
    return 0;
}
