#pragma once

// =============================================================================
// CsvLogger — RAII, one row per cycle. STUB: interface only.
// =============================================================================
// Rows are buffered in memory and flushed in the destructor. Writing to disk
// inside the 1 kHz loop would put filesystem latency in the cycle budget.
// =============================================================================

#include <string>
#include <vector>

namespace kinova_lowlevel {

class CsvLogger {
public:
    explicit CsvLogger(std::string path, std::string header);
    ~CsvLogger();

    CsvLogger(const CsvLogger&)            = delete;
    CsvLogger& operator=(const CsvLogger&) = delete;

    void reserve(std::size_t n);
    void add(std::string row);

private:
    std::string              path_;
    std::string              header_;
    std::vector<std::string> rows_;
};

}  // namespace kinova_lowlevel
