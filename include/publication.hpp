#pragma once
#include "project_a.hpp"

namespace project_a {
class DirectoryLock {
    int fd_ = -1;
public:
    void acquire(const std::filesystem::path&);
    ~DirectoryLock();
};

// Single-process CLI. Cwd changes only while the existing relative writers run.
class RunDirectory {
    DirectoryLock lock_;
    const Config& cfg_;
    std::filesystem::path cwd_, root_, stage_, snapshot_;
    std::string id_;
    bool geometry_, committed_=false;
public:
    RunDirectory(const Config&, const std::filesystem::path& input, bool geometry);
    ~RunDirectory();
    RunDirectory(const RunDirectory&) = delete;
    void publish();
};
std::string dialectName(const Config&);
void reportRejected(const std::filesystem::path& root, const std::filesystem::path& input) noexcept;
}
