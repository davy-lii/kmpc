#pragma once
// Explicit offline start poses for unit tests — never loaded by Config in production.

#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "kmpc/config.hpp"
#include "kmpc/types.hpp"

#ifndef KMPC_TEST_FIXTURE_Q_PATH
#error "KMPC_TEST_FIXTURE_Q_PATH must be set by CMake"
#endif

namespace kmpc {

inline Vec18 load_fixture_sequence(const YAML::Node& root,
                                 const char* key) {
  if (!root[key] || !root[key].IsSequence()) {
    throw ConfigError(std::string("test fixture missing ") + key + " sequence");
  }
  std::vector<double> tmp;
  for (const auto& item : root[key]) {
    tmp.push_back(item.as<double>());
  }
  if (static_cast<int>(tmp.size()) != kNDof) {
    throw ConfigError(std::string("test fixture ") + key + " size != 18");
  }
  Vec18 q = Vec18::Zero();
  for (int i = 0; i < kNDof; ++i) {
    q[i] = tmp[static_cast<std::size_t>(i)];
  }
  if (!q.allFinite()) {
    throw ConfigError(std::string("test fixture ") + key + " non-finite");
  }
  return q;
}

inline const YAML::Node& test_fixture_root() {
  static std::once_flag once;
  static YAML::Node root;
  std::call_once(once, [] {
    root = YAML::LoadFile(KMPC_TEST_FIXTURE_Q_PATH);
  });
  return root;
}

// Field handoff @ begin_task (PREP–LIN planning start on robot).
inline Vec18 test_fixture_q0() {
  static std::once_flag once;
  static Vec18 q = Vec18::Zero();
  std::call_once(once, [] { q = load_fixture_sequence(test_fixture_root(), "q_start"); });
  return q;
}

// At PREP (grasp) before LIN — replaces legacy HOME / q_pref for line-build tests.
inline Vec18 test_fixture_q_at_prep(bool left) {
  static std::once_flag left_once;
  static std::once_flag right_once;
  static Vec18 q_left = Vec18::Zero();
  static Vec18 q_right = Vec18::Zero();
  if (left) {
    std::call_once(left_once, [] {
      q_left = load_fixture_sequence(test_fixture_root(), "q_at_prep_left");
    });
    return q_left;
  }
  std::call_once(right_once, [] {
    q_right = load_fixture_sequence(test_fixture_root(), "q_at_prep_right");
  });
  return q_right;
}

}  // namespace kmpc