#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string_view>

#include "irmv/protocol/external_target.hpp"

// The bounded, DDS-free cache of observed external target sources.
//
// It is protocol-layer state on purpose: the runtime may consume it directly
// (no dependency on the application or on the transport) and the simulation
// application may feed it from the same raw feed. It reads no clock, performs
// no I/O, allocates nothing and never throws; the caller passes the local
// monotonic time it considers "now". It is single-consumer state: one thread
// performs the offers, observations and selections, so it carries no lock.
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
// that discovery is incomplete. While that fence is active, `Select` refuses to
// call any remaining single entry unique, because the denied identity could
// still be a candidate. `LatestFor` deliberately ignores the fence: an active
// owner must keep receiving its own continuation even while an unrelated
// discovery overflow is unresolved.
//
// The fence is time-bounded rather than sticky or slot-count-bound. A refused
// sample keeps the fence alive only until that exact sample could no longer be
// fresh (`stamp_us + freshness_us`). A pressure report without a timestamp
// (`MarkDiscoveryIncomplete()`) is anchored at the next observed local time and
// lasts one freshness window from there. A timestamped overload anchors the
// exact transport receive time. Entries are reclaimed only after their own
// freshness deadline has actually passed; a newer cached sample is never reaped
// by an older out-of-order offer. `Clear()` resets the fence immediately.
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
    Observe(received_us);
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
      // Reclaim only entries whose own freshness deadline has passed at this
      // observation time. A newer cached entry is never treated as expired just
      // because the offer being judged carries an older receive time.
      Reap(received_us);
      if (count_ == entries_.size()) {
        // The denied sample can only still be a candidate until its publisher
        // stamp goes stale; the fence lasts exactly that long, not forever.
        RaisePressure(DeadlineOf(target));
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
    RaisePressure(DeadlineOf(target));
    return ExternalOfferResult::CapacityExceeded;
  }

  // Enumerates the eligible full identities at `now_us`. Expired entries are
  // ignored (they are not removed here so that a const selection is possible);
  // `Reap` reclaims their slots.
  ExternalSelection Select(TimeUs now_us) const {
    return Select(now_us, [](const ExternalSourceView &) { return true; });
  }

  // The application may know that a fresh source is still not eligible for
  // execution (wrong joint count/limits or an incompatible state reference).
  // Such a source must not turn a single legitimate A into "ambiguous", so the
  // predicate filters each fresh view before it is counted. It is called only
  // for fresh entries, performs no allocation here, and cannot suppress the
  // discovery fence: a fenced catalog still reports Ambiguous even if the
  // predicate accepts nothing.
  template <typename Predicate>
  ExternalSelection Select(TimeUs now_us, Predicate eligible) const {
    Observe(now_us);
    ExternalSelection selection;
    const Entry *only = nullptr;
    for (const Entry &entry : entries_) {
      if (!entry.occupied || !IsFresh(entry.view, now_us)) {
        continue;
      }
      if (!eligible(entry.view)) {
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

  // Removes entries whose own freshness deadline has passed at `now_us` and
  // returns how many slots were reclaimed. A future-dated entry (for example a
  // newer A read just before an older B is offered) is not yet due and is never
  // removed by an older observation.
  std::size_t Reap(TimeUs now_us) {
    Observe(now_us);
    std::size_t removed = 0;
    for (Entry &entry : entries_) {
      if (entry.occupied && IsExpired(entry.view, now_us)) {
        entry.occupied = false;
        entry.view = ExternalSourceView{};
        --count_;
        ++removed;
      }
    }
    return removed;
  }

  // Marks selection as unable to determine the full candidate set. The
  // no-argument form remains for callers that only know a pressure event
  // happened: it is anchored at the next observed local time and lasts one
  // freshness window from there, so a transient rejection cannot poison a
  // continuously streaming source forever. Callers that know the exact receive
  // time should use the timestamped overload below.
  void MarkDiscoveryIncomplete() {
    pressure_pending_ = true;
    overflowed_ = true;
  }

  // The exact local monotonic time of the pressure event. The fence lasts until
  // an unknown sample observed then could no longer be fresh.
  void MarkDiscoveryIncomplete(TimeUs observed_us) {
    if (observed_us == 0) {
      MarkDiscoveryIncomplete();
      return;
    }
    RaisePressure(SaturatingAdd(observed_us, freshness_us_));
  }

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
    last_observed_us_ = 0;
    pressure_pending_ = false;
    pressure_set_ = false;
    pressure_until_us_ = 0;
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

  // A negative answer to "is it fresh" is not enough to reclaim a slot: an
  // entry whose timestamps are still in the future is not yet due. Only an
  // entry that has actually crossed its own deadline may be removed.
  bool IsExpired(const ExternalSourceView &view, TimeUs now_us) const {
    if (view.received_us == 0) {
      return true;
    }
    if (now_us < view.received_us) {
      return false;
    }
    if (now_us - view.received_us > freshness_us_) {
      return true;
    }
    const TimeUs stamp_us = view.target.stamp_us;
    if (stamp_us == 0) {
      return true;
    }
    if (now_us < stamp_us) {
      return false;
    }
    return now_us - stamp_us > freshness_us_;
  }

  static TimeUs SaturatingAdd(TimeUs left, TimeUs right) {
    const TimeUs limit = std::numeric_limits<TimeUs>::max();
    return left > limit - right ? limit : left + right;
  }

  // The latest time at which a refused sample could still satisfy both clocks.
  // A fresh sample always has stamp_us <= received_us, so the publisher
  // deadline is the earlier (binding) one; using it releases the fence as soon
  // as the sample could no longer be fresh, not later.
  TimeUs DeadlineOf(const ExternalTarget &target) const {
    return SaturatingAdd(target.stamp_us, freshness_us_);
  }

  // Advances the pressure ledger to the monotonic time actually observed so
  // far. A pending timestamp-less mark is anchored here; an elapsed deadline
  // releases the fence. `Select`, `Offer`, `Reap` are the observation points,
  // so a continuously streaming A cannot keep a transient rejection alive once
  // its own window has passed. The observed floor never moves backwards even if
  // an out-of-order offer carries an older receive time.
  void Observe(TimeUs now_us) const {
    const TimeUs observed_us =
        now_us > last_observed_us_ ? now_us : last_observed_us_;
    last_observed_us_ = observed_us;
    if (pressure_pending_) {
      pressure_pending_ = false;
      RaisePressure(SaturatingAdd(observed_us, freshness_us_));
    }
    if (pressure_set_ && observed_us > pressure_until_us_) {
      pressure_set_ = false;
    }
    overflowed_ = pressure_set_;
  }

  void RaisePressure(TimeUs until_us) const {
    if (!pressure_set_ || until_us > pressure_until_us_) {
      pressure_until_us_ = until_us;
    }
    pressure_set_ = true;
    overflowed_ = true;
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
  // Observation time is read-only state from the caller's point of view; a
  // const Select still advances the deadline.
  mutable TimeUs last_observed_us_{0};
  mutable TimeUs pressure_until_us_{0};
  mutable bool pressure_set_{false};
  mutable bool pressure_pending_{false};
  mutable bool overflowed_{false};
};

}  // namespace irmv::protocol
