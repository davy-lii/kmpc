#pragma once

#include <sstream>
#include <string>

#include "kmpc/fast_trajectory_optimizer.hpp"
#include "kmpc/v2_submit_gate.hpp"

namespace kmpc {

// Same predicate as kmpc_node when polling PlannerWorker (identity + package).
inline bool v2_worker_package_fields_ok(const FastPlanResult& plan,
                                        uint64_t request_generation) {
  return plan.package.task_digest == plan.task_digest &&
         plan.package.generation == request_generation &&
         plan.package.model_digest != 0 && plan.limits_digest != 0 &&
         plan.package.samples.size() >= 2;
}

// One-shot adopt reject diagnostics (not for 250 Hz paths).
inline std::string v2_worker_identity_reject_detail(
    const FastPlanResult& plan, const V2TaskId& request, uint64_t submitted_seq,
    bool package_fields_ok) {
  std::ostringstream os;
  os << "plan_ok=" << (plan.ok ? 1 : 0)
     << " package_fields_ok=" << (package_fields_ok ? 1 : 0)
     << " req_gen=" << request.generation << " req_digest=" << request.digest
     << " plan_gen=" << plan.generation << " plan_digest=" << plan.task_digest
     << " submit_seq=" << submitted_seq << " plan_seq=" << plan.submit_seq
     << " pkg_model_digest=" << plan.package.model_digest
     << " result_limits_digest=" << plan.limits_digest
     << " samples=" << plan.package.samples.size() << " stage_boundaries="
     << plan.package.stage_boundaries.size();
  if (!package_fields_ok) {
    os << " fail=";
    bool first = true;
    auto mark = [&](const char* tag) {
      if (!first) {
        os << ",";
      }
      first = false;
      os << tag;
    };
    if (plan.package.task_digest != plan.task_digest) {
      mark("pkg_task_digest_mismatch");
    }
    if (plan.package.generation != request.generation) {
      mark("pkg_generation_mismatch");
    }
    if (plan.package.model_digest == 0) {
      mark("missing_model_digest");
    }
    if (plan.limits_digest == 0) {
      mark("missing_limits_digest");
    }
    if (plan.package.samples.size() < 2) {
      mark("insufficient_samples");
    }
  }
  const bool seq_ok =
      plan.submit_seq != 0 && plan.submit_seq == submitted_seq;
  if (!seq_ok) {
    os << " seq_mismatch";
  }
  if (plan.generation != request.generation) {
    os << " plan_gen_mismatch";
  }
  if (plan.task_digest != request.digest) {
    os << " plan_digest_mismatch";
  }
  return os.str();
}

}  // namespace kmpc