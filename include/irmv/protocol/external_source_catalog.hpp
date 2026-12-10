#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>

#include "irmv/protocol/external_target.hpp"

// The bounded, DDS-free cache of observed external target sources.
//
// It is protocol-layer state on purpose: the runtime may consume it directly
// (no dependency on the application or on the transport) and the simulation
// application may feed it from the same raw feed. It reads no clock, performs
// no I/O, allocates nothing and never throws; the caller passes the local
// monotonic time it considers "now".
//
// Two independent questions are answered here:
//   * Which full identities are eligible right now? A sample is eligible only
//     when it matches the configured runtime and layout, passes the structural
//     rules, and is fresh on both clocks (publisher stamp and local receive
//     time). `Select` enumerates them: none, exactly one, or ambiguous.
//   * What is the newest eligible sample of one exact identity? `LatestFor`
//     answers that for an already selected source, with no global-newest
//     fallback.
//
// Capacity is fixed and fail-closed. A live entry is never evicted to make room
// for another identity: the new identity is refused and the catalog records
// that discovery is incomplete. While that fence is raised, `Select` refuses to
// call any remaining single entry unique, because the denied identity could
// still be a candidate. `LatestFor` deliberately ignores the fence: an active
// owner must keep receiving its own continuation even while an unrelated
// discovery overflow is unresolved. The fence is released by `Clear`, or when
// `Reap` empties the catalog completely.
namespace irmv::protocol {

// One cached sample with the local receive timestamp the transport assigned.
// The publisher's `target.stamp_us` remains payload provenance and is never
// replaced by, or confused with, `received_us`.
struct ExternalSourceView {
  ExternalTarget target;
  TimeUs received_us{0};
};

// What one offer did. `Accepted` and `Replaced` stored the sample; every other
// result left the cache unchanged.
enum class ExternalOfferResult {
  Accepted,
  Replaced,
  // Same producer identity and same target sequence. The cached sample and its
  // receive time are retained: a replayed duplicate cannot extend expiry.
  Duplicate,
  // Lower target sequence, lower receive time, lower publisher stamp or a
  // regressing source state sequence. The cached newest sample is retained.
  OutOfOrder,
  Invalid,
  WrongRuntime,
  WrongLayout,
  // The sample was already outside the freshness window when it arrived, so it
  // never entered the cache.
  NotFresh,
  // A new full identity arrived while the cache was full of live entries.
  CapacityExceeded,
};

enum class ExternalSelectionKind { None, Unique, Ambiguous };

struct ExternalSelection {
  ExternalSelectionKind kind{ExternalSelectionKind::None};
  std::size_t eligible_count{0};
  // Meaningful only for `Unique`; the other kinds leave it default.
  ExternalSourceView source{};
};

class ExternalSourceCatalog {
 public:
  ExternalSourceCatalog(Id runtime_id, const Text64 &layout_id,
                        TimeUs freshness_us)
      : runtime_id_(runtime_id),
        layout_id_(layout_id),
        freshness_us_(freshness_us) {}

  // Offers one decoded sample with the local monotonic time the transport read
  // it. The full runtime/layout/shape/stamp rules are checked here, so a
  // sample can be offered straight from a transport without a second gate.
  ExternalOfferResult Offer(const ExternalTarget &target, TimeUs received_us) {
    if (received_us == 0 || !IsValidExternalTarget(target)) {
      return ExternalOfferResult::Invalid;
    }
    if (target.runtime_id != runtime_id_) {
      return ExternalOfferResult::WrongRuntime;
    }
    if (target.layout_id.View() != layout_id_.View()) {
      return ExternalOfferResult::WrongLayout;
    }
    if (!IsFresh(view_of(target, received_us), received_us)) {
      return ExternalOfferResult::NotFresh;
    }

    Entry *entry = Find(target.producer_id);
    if (entry != nullptr) {
      const ExternalTarget &cached = entry->view.target;
      if (target.sequence < cached.sequence) {
        return ExternalOfferResult::OutOfOrder;
      }
      if (target.sequence == cached.sequence) {
        // Retain the cached sample and both of its timestamps. This is what
        // prevents a duplicated or rewrapped sample from refreshing a dead
        // stream.
        return ExternalOfferResult::Duplicate;
      }
      if (received_us < entry->view.received_us ||
          target.stamp_us < cached.stamp_us ||
          target.source_state_seq < cached.source_state_seq) {
        return ExternalOfferResult::OutOfOrder;
      }
      entry->view.target = target;
      entry->view.received_us = received_us;
      return ExternalOfferResult::Replaced;
    }

    if (count_ == entries_.size()) {
      // A slot is only reclaimed when its entry has expired at the receive
      // time of the sample being offered. Live entries are never displaced.
      Reap(received_us);
      if (count_ == entries_.size()) {
        overflowed_ = true;
        return ExternalOfferResult::CapacityExceeded;
      }
    }

    for (Entry &candidate : entries_) {
      if (!candidate.occupied) {
        candidate.occupied = true;
        candidate.view = view_of(target, received_us);
        ++count_;
        return ExternalOfferResult::Accepted;
      }
    }

    // Unreachable with the capacity accounting above, but fail closed rather
    // than writing over an entry if it ever is.
    overflowed_ = true;
    return ExternalOfferResult::CapacityExceeded;
  }

  // Enumerates the eligible full identities at `now_us`. Expired entries are
  // ignored (they are not removed here so that a const selection is possible);
  // `Reap` reclaims their slots.
  ExternalSelection Select(TimeUs now_us) const {
    ExternalSelection selection;
    const Entry *only = nullptr;
    for (const Entry &entry : entries_) {
      if (!entry.occupied || !IsFresh(entry.view, now_us)) {
        continue;
      }
      ++selection.eligible_count;
      only = &entry;
    }
    if (overflowed_) {
      // The true candidate count may be larger than what is cached; refusing to
      // name a winner is the only fail-closed answer.
      selection.kind = ExternalSelectionKind::Ambiguous;
      return selection;
    }
    if (selection.eligible_count == 0) {
      selection.kind = ExternalSelectionKind::None;
    } else if (selection.eligible_count == 1) {
      selection.kind = ExternalSelectionKind::Unique;
      selection.source = only->view;
    } else {
      selection.kind = ExternalSelectionKind::Ambiguous;
    }
    return selection;
  }

  // The newest eligible sample of exactly this producer identity. There is no
  // fallback to another source or to a global newest, and the capacity fence
  // does not hide an already selected owner's continuation.
  bool LatestFor(const Id &producer_id, TimeUs now_us,
                 ExternalSourceView *view) const {
    const Entry *entry = Find(producer_id);
    if (entry == nullptr || !IsFresh(entry->view, now_us)) {
      return false;
    }
    if (view != nullptr) {
      *view = entry->view;
    }
    return true;
  }

  // Removes entries that are no longer fresh at `now_us` and returns how many
  // slots were reclaimed. When this reap removes entries and leaves the catalog
  // empty, the discovery fence is released: there is no cached candidate left
  // to enumerate from a stale list. A fence raised while the catalog was
  // already empty is not cleared here, so pressure cannot be dismissed by an
  // idle reap before the next selection.
  std::size_t Reap(TimeUs now_us) {
    std::size_t removed = 0;
    for (Entry &entry : entries_) {
      if (entry.occupied && !IsFresh(entry.view, now_us)) {
        entry.occupied = false;
        entry.view = ExternalSourceView{};
        --count_;
        ++removed;
      }
    }
    if (removed > 0 && count_ == 0) {
      overflowed_ = false;
    }
    return removed;
  }

  // Marks selection as unable to determine the full candidate set. Consumers
  // use this for transport-side pressure (a rejected sample, a handoff drop or
  // a key-slot overflow) that is not visible as a catalog capacity refusal.
  void MarkDiscoveryIncomplete() { overflowed_ = true; }

  std::size_t size() const { return count_; }
  bool overflowed() const { return overflowed_; }
  TimeUs freshness_us() const { return freshness_us_; }
  const Id &runtime_id() const { return runtime_id_; }
  std::string_view layout_id() const { return layout_id_.View(); }

  void Clear() {
    for (Entry &entry : entries_) {
      entry.occupied = false;
      entry.view = ExternalSourceView{};
    }
    count_ = 0;
    overflowed_ = false;
  }

 private:
  struct Entry {
    bool occupied{false};
    ExternalSourceView view{};
  };

  static ExternalSourceView view_of(const ExternalTarget &target,
                                    TimeUs received_us) {
    ExternalSourceView view;
    view.target = target;
    view.received_us = received_us;
    return view;
  }

  // Both clocks must be inside the same window. A publisher stamp in the future
  // or a receive time that went backwards is not "fresh by a large unsigned
  // difference": it is unusable.
  bool IsFresh(const ExternalSourceView &view, TimeUs now_us) const {
    if (view.received_us == 0 || view.received_us > now_us) {
      return false;
    }
    if (now_us - view.received_us > freshness_us_) {
      return false;
    }
    const TimeUs stamp_us = view.target.stamp_us;
    if (stamp_us == 0 || stamp_us > now_us) {
      return false;
    }
    return now_us - stamp_us <= freshness_us_;
  }

  Entry *Find(const Id &producer_id) {
    for (Entry &entry : entries_) {
      if (entry.occupied && entry.view.target.producer_id == producer_id) {
        return &entry;
      }
    }
    return nullptr;
  }

  const Entry *Find(const Id &producer_id) const {
    for (const Entry &entry : entries_) {
      if (entry.occupied && entry.view.target.producer_id == producer_id) {
        return &entry;
      }
    }
    return nullptr;
  }

  Id runtime_id_{};
  Text64 layout_id_;
  TimeUs freshness_us_{0};
  std::array<Entry, kExternalSourceCapacity> entries_{};
  std::size_t count_{0};
  bool overflowed_{false};
};

}  // namespace irmv::protocol
