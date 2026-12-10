#pragma once

// Who produces the joint targets of the local locomotion behaviour. It is
// chosen once at startup and never changes while the process runs: switching
// sources is a stop, an initialization and a new authorization, not a hot
// swap.
//
// `External` is a behaviour state of its own, not a value of this enum: the
// operator requests it from Ready with the external key, and the source of its
// frames is the selected producer process rather than a locally configured
// policy. This enum therefore only names the policy this process may run.
namespace irmv::application {

enum class LocomotionSource {
  // No local policy at all: the operator may ask for the locomotion behaviour,
  // but nothing is there to produce a first frame, so the behaviour keeps
  // holding Ready. This is what a deployment without a configured model
  // resolves to, and it is the shipped Fake configuration's own mode.
  None,
  // The model named by `application.policy.model_path`, run in this process.
  Local,
};

}  // namespace irmv::application
