#include "io/RobotOcctMeshCache.h"

#include "io/RobotOcctModelImporter.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <future>
#include <memory>
#include <mutex>
#include <unordered_map>

namespace
{
    struct CacheEntry
    {
        std::shared_ptr<RobotOcctMeshData> mesh;
        std::filesystem::file_time_type writeTime{};
        double maxAbsCoordinate = 0.0;
        bool valid = false;
    };

    std::mutex g_cacheMutex;
    std::unordered_map<std::string, CacheEntry> g_cache;

    std::string normalizeCacheKey(const std::string& filePath)
    {
        try
        {
            return std::filesystem::weakly_canonical(std::filesystem::path(filePath)).string();
        }
        catch (...)
        {
            return filePath;
        }
    }

    double computeMaxAbsCoordinate(const RobotOcctMeshData& mesh)
    {
        double maxAbs = 0.0;
        for (size_t index = 0; index + 2 < mesh.vertices.size(); index += 3)
        {
            maxAbs = std::max(maxAbs, static_cast<double>(std::abs(mesh.vertices[index])));
            maxAbs = std::max(maxAbs, static_cast<double>(std::abs(mesh.vertices[index + 1])));
            maxAbs = std::max(maxAbs, static_cast<double>(std::abs(mesh.vertices[index + 2])));
        }
        return maxAbs;
    }

    bool loadEntry(const std::string& filePath, CacheEntry& outEntry, std::string& errorMessage)
    {
        if (filePath.empty() || !std::filesystem::exists(filePath))
        {
            errorMessage = "文件不存在";
            return false;
        }

        const std::string cacheKey = normalizeCacheKey(filePath);
        const auto writeTime = std::filesystem::last_write_time(filePath);

        {
            std::lock_guard<std::mutex> lock(g_cacheMutex);
            const auto found = g_cache.find(cacheKey);
            if (found != g_cache.end() && found->second.valid && found->second.writeTime == writeTime)
            {
                outEntry = found->second;
                return true;
            }
        }

        CacheEntry loaded;
        loaded.mesh = std::make_shared<RobotOcctMeshData>();
        loaded.writeTime = writeTime;
        if (!RobotOcctModelImporter::importFile(filePath, *loaded.mesh, errorMessage))
        {
            return false;
        }
        loaded.maxAbsCoordinate = computeMaxAbsCoordinate(*loaded.mesh);
        loaded.valid = true;

        {
            std::lock_guard<std::mutex> lock(g_cacheMutex);
            g_cache[cacheKey] = loaded;
        }

        outEntry = loaded;
        return true;
    }
}

std::shared_ptr<const RobotOcctMeshData> RobotOcctMeshCache::sharedMeshForPath(
    const std::string& filePath,
    std::string& errorMessage)
{
    CacheEntry entry;
    if (!loadEntry(filePath, entry, errorMessage) || !entry.mesh)
    {
        return nullptr;
    }
    return entry.mesh;
}

bool RobotOcctMeshCache::getOrLoad(
    const std::string& filePath,
    RobotOcctMeshData& outMesh,
    std::string& errorMessage)
{
    const std::shared_ptr<const RobotOcctMeshData> mesh = sharedMeshForPath(filePath, errorMessage);
    if (!mesh)
    {
        return false;
    }
    outMesh = *mesh;
    return true;
}

double RobotOcctMeshCache::maxAbsCoordinateForPath(const std::string& filePath)
{
    CacheEntry entry;
    std::string errorMessage;
    if (!loadEntry(filePath, entry, errorMessage))
    {
        return 0.0;
    }
    return entry.maxAbsCoordinate;
}

void RobotOcctMeshCache::warmPaths(const std::vector<std::string>& filePaths)
{
    std::vector<std::future<void>> tasks;
    tasks.reserve(filePaths.size());
    for (const std::string& filePath : filePaths)
    {
        if (filePath.empty())
        {
            continue;
        }
        tasks.push_back(std::async(std::launch::async, [filePath]() {
            CacheEntry entry;
            std::string errorMessage;
            loadEntry(filePath, entry, errorMessage);
        }));
    }
    for (std::future<void>& task : tasks)
    {
        if (task.valid())
        {
            task.get();
        }
    }
}

void RobotOcctMeshCache::clear()
{
    std::lock_guard<std::mutex> lock(g_cacheMutex);
    g_cache.clear();
}
