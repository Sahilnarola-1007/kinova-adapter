#include "kinova_lowlevel/CsvLogger.hpp"

#include <fstream>
#include <iostream>
#include <utility>

namespace kinova_lowlevel {

CsvLogger::CsvLogger(std::string path, std::string header)
    : path_(std::move(path)), header_(std::move(header)) {}

CsvLogger::~CsvLogger() {
    std::ofstream f(path_);
    if (!f) {
        std::cerr << "CsvLogger: failed to open " << path_ << "\n";
        return;
    }
    f << header_ << "\n";
    for (const auto& r : rows_) f << r << "\n";
    std::cout << "CsvLogger: wrote " << rows_.size() << " rows to " << path_ << "\n";
}

void CsvLogger::reserve(std::size_t n) { rows_.reserve(n); }
void CsvLogger::add(std::string row)   { rows_.push_back(std::move(row)); }

}  // namespace kinova_lowlevel
