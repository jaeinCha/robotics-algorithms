// Occupancy grid and the shared grid test-case loader.
//
// Case files are described in common/python/gridcase.py. The same files are
// read by the Python, C++, and TypeScript tests.
#pragma once

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace ra {

struct Cell {
  int r = 0;
  int c = 0;
  bool operator==(const Cell& o) const { return r == o.r && c == o.c; }
  bool operator!=(const Cell& o) const { return !(*this == o); }
};

class Grid {
 public:
  Grid(int rows, int cols) : rows_(rows), cols_(cols), blocked_(rows * cols, false) {}

  int rows() const { return rows_; }
  int cols() const { return cols_; }
  bool in_bounds(Cell p) const { return p.r >= 0 && p.r < rows_ && p.c >= 0 && p.c < cols_; }
  bool blocked(Cell p) const { return blocked_[index(p)]; }
  bool free(Cell p) const { return in_bounds(p) && !blocked(p); }
  void set_blocked(Cell p, bool value) { blocked_[index(p)] = value; }
  int index(Cell p) const { return p.r * cols_ + p.c; }

 private:
  int rows_;
  int cols_;
  std::vector<bool> blocked_;
};

struct GridCase {
  std::string name;
  std::string description;
  Grid grid{0, 0};
  Cell start;
  Cell goal;
  int connectivity = 4;
  double cost = std::numeric_limits<double>::infinity();  // infinity: no path
};

inline GridCase load_case(const std::filesystem::path& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot open " + path.string());
  GridCase gc;
  gc.name = path.stem().string();
  std::vector<std::string> rows;
  std::string line;
  while (std::getline(in, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.empty()) continue;
    if (line[0] == '%') {
      std::string text = line.substr(line.find_first_not_of("% "));
      auto colon = text.find(':');
      std::string key = text.substr(0, colon);
      std::string value = colon == std::string::npos ? "" : text.substr(text.find_first_not_of(' ', colon + 1));
      if (key == "connectivity") gc.connectivity = std::stoi(value);
      else if (key == "cost") gc.cost = value == "none" ? std::numeric_limits<double>::infinity() : std::stod(value);
      else if (gc.description.empty()) gc.description = text;
    } else {
      rows.push_back(line);
    }
  }
  if (rows.empty()) throw std::runtime_error(gc.name + ": no grid rows");
  gc.grid = Grid(static_cast<int>(rows.size()), static_cast<int>(rows[0].size()));
  bool has_start = false, has_goal = false;
  for (int r = 0; r < static_cast<int>(rows.size()); ++r) {
    if (rows[r].size() != rows[0].size()) throw std::runtime_error(gc.name + ": ragged rows");
    for (int c = 0; c < static_cast<int>(rows[r].size()); ++c) {
      char ch = rows[r][c];
      if (ch == '#') gc.grid.set_blocked({r, c}, true);
      else if (ch == 'S') { gc.start = {r, c}; has_start = true; }
      else if (ch == 'G') { gc.goal = {r, c}; has_goal = true; }
      else if (ch != '.') throw std::runtime_error(gc.name + ": unknown cell character");
    }
  }
  if (!has_start || !has_goal) throw std::runtime_error(gc.name + ": needs one 'S' and one 'G'");
  return gc;
}

inline std::vector<GridCase> load_cases(const std::filesystem::path& dir) {
  std::vector<std::filesystem::path> files;
  for (const auto& entry : std::filesystem::directory_iterator(dir)) {
    if (entry.path().extension() == ".txt") files.push_back(entry.path());
  }
  std::sort(files.begin(), files.end());
  std::vector<GridCase> cases;
  for (const auto& f : files) cases.push_back(load_case(f));
  return cases;
}

}  // namespace ra
