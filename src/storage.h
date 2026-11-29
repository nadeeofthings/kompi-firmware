#pragma once

#include "tracker_engine.h"

namespace kompi {

class StorageManager {
public:
    TrackerConfig loadConfig();
    void saveConfig(const TrackerConfig& cfg);
};

}  // namespace kompi
