// The bounded external source catalog: what one runtime or application may
// offer it, what it prefers to keep, what it expires, and what it refuses to
// decide. Everything here is a pure function of the samples and the local
// monotonic time the caller supplies, so no DDS domain and no clock of its own
// is involved.
#include "irmv/protocol/external_source_catalog.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <limits>
#include <string_view>

#include "irmv/protocol/external_target.hpp"
#include "support/check.hpp"

namespace {

using namespace irmv::protocol;

Id MakeId(std::uint8_t seed) {
  Id id{};
  for (std::size_t index = 0; index < id.size(); ++index) {
    id[index] = static_cast<std::uint8_t>(seed + index * 3);
  }
  return id;
}

Text64 MakeText(std::string_view value) {
  Text64 text;
  if (!text.Assign(value)) {
    text.count = 0;
  }
  return text;
}

ExternalTarget MakeTarget(std::uint8_t producer, Sequence sequence,
                          TimeUs stamp_us) {
  ExternalTarget target;
  target.runtime_id = MakeId(0x40);
  target.producer_id = MakeId(producer);
  target.sequence = sequence;
  target.source_state_seq = 100 + sequence;
  target.stamp_us = stamp_us;
  target.layout_id = MakeText("layout-a");
  target.joints.count = 7;
  for (std::uint32_t index = 0; index < target.joints.count; ++index) {
    const double value = static_cast<double>(producer) + 0.01 * index;
    target.joints.q[index] = value;
    target.joints.dq[index] = value * 0.1;
    target.joints.tau_ff[index] = value * 0.2;
    target.joints.kp[index] = value * 10.0;
    target.joints.kd[index] = value * 0.5;
  }
  return target;
}

bool SameId(const Id &left, const Id &right) { return left == right; }

bool SameTarget(const ExternalTarget &left, const ExternalTarget &right) {
  return left.protocol_version == right.protocol_version &&
         SameId(left.runtime_id, right.runtime_id) &&
         SameId(left.producer_id, right.producer_id) &&
         left.sequence == right.sequence &&
         left.source_state_seq == right.source_state_seq &&
         left.stamp_us == right.stamp_us &&
         left.layout_id.View() == right.layout_id.View() &&
         left.joints.count == right.joints.count &&
         left.joints.q == right.joints.q && left.joints.dq == right.joints.dq &&
         left.joints.tau_ff == right.joints.tau_ff &&
         left.joints.kp == right.joints.kp && left.joints.kd == right.joints.kd;
}

ExternalSourceCatalog MakeCatalog(TimeUs freshness_us = 10'000) {
  return ExternalSourceCatalog(MakeId(0x40), MakeText("layout-a"),
                               freshness_us);
}

// Two producers stream at the same time: each keeps its own newest sample, and
// the catalog enumerates the two of them rather than picking a global newest.
int TwoConcurrentSources() {
  ExternalSourceCatalog catalog = MakeCatalog();
  const ExternalTarget a1 = MakeTarget(0x11, 1, 1'000);
  const ExternalTarget b1 = MakeTarget(0x22, 1, 1'000);
  CHECK(catalog.Offer(a1, 1'000) == ExternalOfferResult::Accepted);
  CHECK(catalog.Offer(b1, 1'000) == ExternalOfferResult::Accepted);
  CHECK(catalog.size() == 2);

  const ExternalTarget a2 = MakeTarget(0x11, 2, 2'000);
  const ExternalTarget b2 = MakeTarget(0x22, 7, 2'500);
  CHECK(catalog.Offer(a2, 2'000) == ExternalOfferResult::Replaced);
  CHECK(catalog.Offer(b2, 2'500) == ExternalOfferResult::Replaced);
  CHECK(catalog.size() == 2);

  ExternalSourceView latest;
  CHECK(catalog.LatestFor(a2.producer_id, 3'000, &latest));
  CHECK(latest.received_us == 2'000);
  CHECK(SameTarget(latest.target, a2));
  CHECK(catalog.LatestFor(b2.producer_id, 3'000, &latest));
  CHECK(latest.received_us == 2'500);
  CHECK(SameTarget(latest.target, b2));

  const ExternalSelection selection = catalog.Select(3'000);
  CHECK(selection.kind == ExternalSelectionKind::Ambiguous);
  CHECK(selection.eligible_count == 2);
  CHECK(!catalog.overflowed());
  return 0;
}

// Freshness is the local receive age and the publisher stamp age together. A
// replayed duplicate may not refresh either: expiry must not be extended by a
// cached rewrap, and an expired exact ID stays unavailable.
int ExpiryAndReplay() {
  ExternalSourceCatalog catalog = MakeCatalog(1'000);
  const ExternalTarget first = MakeTarget(0x11, 1, 1'000);
  CHECK(catalog.Offer(first, 1'000) == ExternalOfferResult::Accepted);

  ExternalSelection selection = catalog.Select(1'500);
  CHECK(selection.kind == ExternalSelectionKind::Unique);
  CHECK(SameTarget(selection.source.target, first));

  // 1001 us after both stamps: stale on both clocks.
  selection = catalog.Select(2'001);
  CHECK(selection.kind == ExternalSelectionKind::None);
  ExternalSourceView latest;
  CHECK(!catalog.LatestFor(first.producer_id, 2'001, &latest));

  // A duplicate carries a fresh publisher stamp but the same sequence. It is
  // refused as a duplicate and does not touch the stored receive time, so the
  // source stays expired instead of being revived by a replay.
  ExternalTarget replay = first;
  replay.stamp_us = 5'000;
  CHECK(catalog.Offer(replay, 5'000) == ExternalOfferResult::Duplicate);
  CHECK(!catalog.LatestFor(first.producer_id, 5'001, &latest));
  CHECK(catalog.size() == 1);

  // A genuinely newer sample is accepted again and refreshes both clocks.
  const ExternalTarget second = MakeTarget(0x11, 2, 5'001);
  CHECK(catalog.Offer(second, 5'001) == ExternalOfferResult::Replaced);
  CHECK(catalog.LatestFor(first.producer_id, 5'500, &latest));
  CHECK(latest.received_us == 5'001);
  CHECK(SameTarget(latest.target, second));

  // A sample that is already stale when it arrives (publisher stamp older than
  // the freshness window) is refused instead of entering the cache.
  ExternalTarget delayed = MakeTarget(0x22, 1, 100);
  CHECK(catalog.Offer(delayed, 9'000) == ExternalOfferResult::NotFresh);
  CHECK(!catalog.LatestFor(delayed.producer_id, 9'000, &latest));

  // The publisher clock is independently required: a missing stamp or a stamp
  // from the future is not a fresh target even if it was just received.
  ExternalTarget no_stamp = MakeTarget(0x22, 1, 0);
  CHECK(catalog.Offer(no_stamp, 9'000) == ExternalOfferResult::NotFresh);
  ExternalTarget future_stamp = MakeTarget(0x22, 1, 10'000);
  CHECK(catalog.Offer(future_stamp, 9'000) == ExternalOfferResult::NotFresh);
  CHECK(!catalog.LatestFor(future_stamp.producer_id, 9'000, &latest));

  // The publisher stamp can expire while the local receive time is still well
  // inside the window; the target is then stale on the publisher clock.
  ExternalSourceCatalog publisher_clock = MakeCatalog(1'000);
  ExternalTarget aged_publisher = MakeTarget(0x11, 1, 500);
  CHECK(publisher_clock.Offer(aged_publisher, 1'500) ==
        ExternalOfferResult::Accepted);
  CHECK(publisher_clock.Select(1'500).kind == ExternalSelectionKind::Unique);
  CHECK(publisher_clock.Select(1'501).kind == ExternalSelectionKind::None);
  CHECK(!publisher_clock.LatestFor(aged_publisher.producer_id, 1'501, &latest));
  return 0;
}

// Order inside one source: duplicate sequence, lower sequence, a receive time
// that goes backwards, a publisher stamp that goes backwards and a source
// state sequence that regresses all keep the existing newest sample.
int DuplicatesAndOrder() {
  ExternalSourceCatalog catalog = MakeCatalog(100'000);
  const ExternalTarget first = MakeTarget(0x11, 5, 1'000);
  CHECK(catalog.Offer(first, 1'000) == ExternalOfferResult::Accepted);

  ExternalTarget duplicate = MakeTarget(0x11, 5, 2'000);
  CHECK(catalog.Offer(duplicate, 2'000) == ExternalOfferResult::Duplicate);
  ExternalSourceView latest;
  CHECK(catalog.LatestFor(first.producer_id, 2'100, &latest));
  CHECK(latest.received_us == 1'000);
  CHECK(SameTarget(latest.target, first));

  const ExternalTarget older = MakeTarget(0x11, 4, 2'000);
  CHECK(catalog.Offer(older, 2'000) == ExternalOfferResult::OutOfOrder);

  const ExternalTarget newer_sequence_older_receive = MakeTarget(0x11, 6, 900);
  CHECK(catalog.Offer(newer_sequence_older_receive, 900) ==
        ExternalOfferResult::OutOfOrder);

  ExternalTarget newer_sequence_older_stamp = MakeTarget(0x11, 7, 500);
  CHECK(catalog.Offer(newer_sequence_older_stamp, 3'000) ==
        ExternalOfferResult::OutOfOrder);

  ExternalTarget source_state_regression = MakeTarget(0x11, 8, 3'000);
  source_state_regression.source_state_seq = first.source_state_seq - 1;
  CHECK(catalog.Offer(source_state_regression, 3'000) ==
        ExternalOfferResult::OutOfOrder);

  const ExternalTarget newest = MakeTarget(0x11, 9, 3'100);
  CHECK(catalog.Offer(newest, 3'100) == ExternalOfferResult::Replaced);
  CHECK(catalog.LatestFor(first.producer_id, 3'200, &latest));
  CHECK(latest.received_us == 3'100);
  CHECK(SameTarget(latest.target, newest));
  return 0;
}

// A malformed sample never enters the cache and never disturbs a good one.
int InvalidSamples() {
  ExternalSourceCatalog catalog = MakeCatalog();
  ExternalSourceView latest;

  ExternalTarget target = MakeTarget(0x11, 1, 1'000);
  target.protocol_version = 2;
  CHECK(catalog.Offer(target, 1'000) == ExternalOfferResult::Invalid);
  CHECK(catalog.size() == 0);

  target = MakeTarget(0x11, 1, 1'000);
  target.producer_id = kNoId;
  CHECK(catalog.Offer(target, 1'000) == ExternalOfferResult::Invalid);

  target = MakeTarget(0x11, 1, 1'000);
  target.runtime_id = kNoId;
  CHECK(catalog.Offer(target, 1'000) == ExternalOfferResult::Invalid);

  target = MakeTarget(0x11, 0, 1'000);
  CHECK(catalog.Offer(target, 1'000) == ExternalOfferResult::Invalid);

  target = MakeTarget(0x11, 1, 1'000);
  target.source_state_seq = 0;
  CHECK(catalog.Offer(target, 1'000) == ExternalOfferResult::Invalid);

  target = MakeTarget(0x11, 1, 1'000);
  target.joints.count = 0;
  CHECK(catalog.Offer(target, 1'000) == ExternalOfferResult::Invalid);

  target = MakeTarget(0x11, 1, 1'000);
  target.joints.count = static_cast<std::uint32_t>(kMaxJoints + 1);
  CHECK(catalog.Offer(target, 1'000) == ExternalOfferResult::Invalid);

  target = MakeTarget(0x11, 1, 1'000);
  target.joints.q[3] = std::numeric_limits<double>::quiet_NaN();
  CHECK(catalog.Offer(target, 1'000) == ExternalOfferResult::Invalid);

  target = MakeTarget(0x11, 1, 1'000);
  target.layout_id.count = static_cast<std::uint32_t>(kMaxNameBytes + 1);
  CHECK(catalog.Offer(target, 1'000) == ExternalOfferResult::Invalid);

  target = MakeTarget(0x11, 1, 1'000);
  CHECK(catalog.Offer(target, 0) == ExternalOfferResult::Invalid);

  CHECK(catalog.size() == 0);
  CHECK(!catalog.overflowed());
  CHECK(catalog.Select(1'000).kind == ExternalSelectionKind::None);

  // A good sample after all refusals is still accepted normally.
  CHECK(catalog.Offer(target, 1'000) == ExternalOfferResult::Accepted);
  CHECK(catalog.LatestFor(target.producer_id, 1'100, &latest));
  CHECK(SameTarget(latest.target, target));
  return 0;
}

// Every sample is checked against the one runtime and layout the consumer
// declared. A wrong instance is refused whole and cannot replace the good
// sample of the same producer identity.
int RuntimeAndLayoutMismatch() {
  ExternalSourceCatalog catalog = MakeCatalog();
  const ExternalTarget good = MakeTarget(0x11, 1, 1'000);
  CHECK(catalog.Offer(good, 1'000) == ExternalOfferResult::Accepted);

  ExternalTarget wrong_runtime = MakeTarget(0x11, 2, 1'100);
  wrong_runtime.runtime_id = MakeId(0x41);
  CHECK(catalog.Offer(wrong_runtime, 1'100) ==
        ExternalOfferResult::WrongRuntime);

  ExternalTarget wrong_layout = MakeTarget(0x11, 3, 1'200);
  wrong_layout.layout_id = MakeText("layout-b");
  CHECK(catalog.Offer(wrong_layout, 1'200) == ExternalOfferResult::WrongLayout);

  ExternalSourceView latest;
  CHECK(catalog.LatestFor(good.producer_id, 1'500, &latest));
  CHECK(SameTarget(latest.target, good));

  const ExternalTarget fresh_target = MakeTarget(0x22, 1, 1'400);
  ExternalTarget fresh_wrong_runtime = fresh_target;
  fresh_wrong_runtime.runtime_id = MakeId(0x42);
  CHECK(catalog.Offer(fresh_wrong_runtime, 1'400) ==
        ExternalOfferResult::WrongRuntime);
  CHECK(!catalog.LatestFor(fresh_target.producer_id, 1'500, &latest));
  CHECK(catalog.size() == 1);
  return 0;
}

// The catalog is fixed-capacity. Overflowing it refuses the new identity, keeps
// every existing newest sample and makes selection fail closed until the whole
// catalog is cleared or drained: a partial list is never a unique selection.
int CapacityOverflow() {
  ExternalSourceCatalog catalog = MakeCatalog();
  for (std::size_t index = 0; index < kExternalSourceCapacity; ++index) {
    const ExternalTarget target =
        MakeTarget(static_cast<std::uint8_t>(index + 1), 1, 1'000);
    CHECK(catalog.Offer(target, 1'000) == ExternalOfferResult::Accepted);
  }
  CHECK(catalog.size() == kExternalSourceCapacity);
  CHECK(!catalog.overflowed());

  const ExternalTarget overflow = MakeTarget(
      static_cast<std::uint8_t>(kExternalSourceCapacity + 1), 1, 1'000);
  CHECK(catalog.Offer(overflow, 1'000) ==
        ExternalOfferResult::CapacityExceeded);
  CHECK(catalog.overflowed());
  CHECK(catalog.size() == kExternalSourceCapacity);

  ExternalSourceView latest;
  CHECK(!catalog.LatestFor(overflow.producer_id, 1'100, &latest));
  const ExternalTarget kept = MakeTarget(3, 1, 1'000);
  CHECK(catalog.LatestFor(kept.producer_id, 1'100, &latest));
  CHECK(SameTarget(latest.target, kept));

  const ExternalSelection selection = catalog.Select(1'100);
  CHECK(selection.kind == ExternalSelectionKind::Ambiguous);
  CHECK(selection.eligible_count == kExternalSourceCapacity);
  CHECK(catalog.overflowed());

  // Once every entry is reaped the catalog is empty and the overflow fence is
  // released; a new source may then be discovered from scratch.
  CHECK(catalog.Reap(1'000'000) == kExternalSourceCapacity);
  CHECK(catalog.size() == 0);
  CHECK(!catalog.overflowed());
  CHECK(catalog.Select(1'000'000).kind == ExternalSelectionKind::None);

  const ExternalTarget after = MakeTarget(0x31, 1, 1'001'000);
  CHECK(catalog.Offer(after, 1'001'000) == ExternalOfferResult::Accepted);
  const ExternalSelection single = catalog.Select(1'001'100);
  CHECK(single.kind == ExternalSelectionKind::Unique);
  CHECK(SameTarget(single.source.target, after));

  catalog.MarkDiscoveryIncomplete();
  CHECK(catalog.overflowed());
  CHECK(catalog.Select(1'001'100).kind == ExternalSelectionKind::Ambiguous);
  CHECK(catalog.LatestFor(after.producer_id, 1'001'100, &latest));
  CHECK(SameTarget(latest.target, after));
  catalog.Clear();
  CHECK(catalog.size() == 0);
  CHECK(!catalog.overflowed());
  return 0;
}

// Selecting A is a statement about A alone: a later, faster B may make the
// enumeration ambiguous, but it can neither evict A's cached newest sample nor
// change what LatestFor(A) returns.
int SelectedUnaffectedByLaterSource() {
  ExternalSourceCatalog catalog = MakeCatalog();
  const ExternalTarget a = MakeTarget(0x11, 1, 1'000);
  CHECK(catalog.Offer(a, 1'000) == ExternalOfferResult::Accepted);

  ExternalSelection selection = catalog.Select(1'100);
  CHECK(selection.kind == ExternalSelectionKind::Unique);
  CHECK(SameTarget(selection.source.target, a));

  const ExternalTarget b = MakeTarget(0x22, 1, 1'200);
  CHECK(catalog.Offer(b, 1'200) == ExternalOfferResult::Accepted);
  selection = catalog.Select(1'300);
  CHECK(selection.kind == ExternalSelectionKind::Ambiguous);

  for (Sequence sequence = 2; sequence < 50; ++sequence) {
    const ExternalTarget faster = MakeTarget(0x22, sequence, 1'200 + sequence);
    CHECK(catalog.Offer(faster, 1'200 + sequence) ==
          ExternalOfferResult::Replaced);
  }

  ExternalSourceView latest;
  CHECK(catalog.LatestFor(a.producer_id, 1'400, &latest));
  CHECK(latest.received_us == 1'000);
  CHECK(SameTarget(latest.target, a));

  CHECK(catalog.LatestFor(b.producer_id, 1'400, &latest));
  CHECK(latest.target.sequence == 49);
  return 0;
}

// A capacity refusal is fenced for exactly as long as the refused sample could
// still be fresh. Peer expiry alone must not clear the fence while an omitted,
// slightly newer ninth source is still inside its own window.
int OverflowFenceTracksOmittedDeadline() {
  ExternalSourceCatalog catalog = MakeCatalog(1'000);
  for (std::size_t index = 0; index < kExternalSourceCapacity; ++index) {
    const ExternalTarget target =
        MakeTarget(static_cast<std::uint8_t>(index + 1), 1, 1'000);
    CHECK(catalog.Offer(target, 1'000) == ExternalOfferResult::Accepted);
  }

  const ExternalTarget omitted = MakeTarget(9, 1, 1'050);
  CHECK(catalog.Offer(omitted, 1'050) == ExternalOfferResult::CapacityExceeded);
  CHECK(catalog.overflowed());

  // The eight cached peers crossed their deadline at 2000, but the omitted
  // sample is 50 us newer and could still be fresh until 2050.
  ExternalSelection selection = catalog.Select(2'001);
  CHECK(selection.kind == ExternalSelectionKind::Ambiguous);
  CHECK(selection.eligible_count == 0);
  CHECK(catalog.overflowed());
  selection = catalog.Select(2'050);
  CHECK(selection.kind == ExternalSelectionKind::Ambiguous);

  // Only after its own deadline has passed can the fence clear; nothing else
  // is left fresh, so the enumeration is then legitimately empty.
  selection = catalog.Select(2'051);
  CHECK(selection.kind == ExternalSelectionKind::None);
  CHECK(!catalog.overflowed());
  return 0;
}

// A transient pressure report is bounded rather than permanent, both with the
// compatibility no-argument form and with an exact observed time. A
// continuously streaming source must become uniquely selectable again once the
// pressure window has passed.
int PressureFenceIsBounded() {
  ExternalSourceCatalog catalog = MakeCatalog(1'000);
  const ExternalTarget first = MakeTarget(0x11, 1, 1'000);
  CHECK(catalog.Offer(first, 1'000) == ExternalOfferResult::Accepted);

  catalog.MarkDiscoveryIncomplete();
  CHECK(catalog.overflowed());
  // The first observation anchors the untimed report at 1000; the fence lasts
  // through 2000.
  CHECK(catalog.Select(1'000).kind == ExternalSelectionKind::Ambiguous);
  const ExternalTarget second = MakeTarget(0x11, 2, 1'500);
  CHECK(catalog.Offer(second, 1'500) == ExternalOfferResult::Replaced);
  CHECK(catalog.Select(2'000).kind == ExternalSelectionKind::Ambiguous);
  ExternalSelection selection = catalog.Select(2'001);
  CHECK(selection.kind == ExternalSelectionKind::Unique);
  CHECK(SameTarget(selection.source.target, second));
  CHECK(!catalog.overflowed());

  // The timestamped form anchors the exact receive time and expires relative
  // to it, not to when the next selection happens to run.
  catalog.MarkDiscoveryIncomplete(3'000);
  CHECK(catalog.Select(3'500).kind == ExternalSelectionKind::Ambiguous);
  const ExternalTarget third = MakeTarget(0x11, 3, 3'500);
  CHECK(catalog.Offer(third, 3'500) == ExternalOfferResult::Replaced);
  CHECK(catalog.Select(4'000).kind == ExternalSelectionKind::Ambiguous);
  selection = catalog.Select(4'001);
  CHECK(selection.kind == ExternalSelectionKind::Unique);
  CHECK(SameTarget(selection.source.target, third));
  CHECK(!catalog.overflowed());
  return 0;
}

// An out-of-order offer with an older receive time must not reap a cached
// sample that is newer than that offer. Reclaim is age-based only after the
// cached entry's own deadline has passed.
int ReapDoesNotRemoveFutureSample() {
  ExternalSourceCatalog catalog = MakeCatalog(1'000);
  for (std::size_t index = 0; index < kExternalSourceCapacity - 1; ++index) {
    const ExternalTarget peer =
        MakeTarget(static_cast<std::uint8_t>(index + 1), 1, 1);
    CHECK(catalog.Offer(peer, 1) == ExternalOfferResult::Accepted);
  }
  const ExternalTarget newer = MakeTarget(0x70, 1, 1'100);
  CHECK(catalog.Offer(newer, 1'100) == ExternalOfferResult::Accepted);
  CHECK(catalog.size() == kExternalSourceCapacity);

  const ExternalTarget older_offer = MakeTarget(0x71, 1, 1'000);
  CHECK(catalog.Offer(older_offer, 1'050) == ExternalOfferResult::Accepted);
  CHECK(catalog.size() == 2);

  ExternalSourceView latest;
  CHECK(catalog.LatestFor(newer.producer_id, 1'200, &latest));
  CHECK(SameTarget(latest.target, newer));
  CHECK(catalog.LatestFor(older_offer.producer_id, 1'200, &latest));
  CHECK(SameTarget(latest.target, older_offer));
  return 0;
}

// A fresh but execution-ineligible source must not turn a single eligible A
// into "ambiguous"; the predicate filters views before counting. The discovery
// fence still dominates the predicate.
int PredicateSelection() {
  ExternalSourceCatalog catalog = MakeCatalog();
  const ExternalTarget a = MakeTarget(0x11, 1, 1'000);
  const ExternalTarget b = MakeTarget(0x22, 1, 1'000);
  CHECK(catalog.Offer(a, 1'000) == ExternalOfferResult::Accepted);
  CHECK(catalog.Offer(b, 1'000) == ExternalOfferResult::Accepted);
  CHECK(catalog.Select(1'100).kind == ExternalSelectionKind::Ambiguous);

  const auto only_a = [&b](const ExternalSourceView &view) {
    return view.target.producer_id != b.producer_id;
  };
  ExternalSelection selection = catalog.Select(1'100, only_a);
  CHECK(selection.kind == ExternalSelectionKind::Unique);
  CHECK(selection.eligible_count == 1);
  CHECK(SameTarget(selection.source.target, a));

  const auto none = [](const ExternalSourceView &) { return false; };
  CHECK(catalog.Select(1'100, none).kind == ExternalSelectionKind::None);

  // Pressure is independent of the predicate: one otherwise-eligible A is
  // still not unique while discovery may be incomplete.
  catalog.MarkDiscoveryIncomplete(1'100);
  selection = catalog.Select(1'100, only_a);
  CHECK(selection.kind == ExternalSelectionKind::Ambiguous);
  CHECK(selection.eligible_count == 1);
  CHECK(catalog.overflowed());
  return 0;
}

// Full identities, not a global newest: two sources may carry the same
// sequence, stamp and frame and still stay distinct entries.
int FullIdentities() {
  ExternalSourceCatalog catalog = MakeCatalog();
  const ExternalTarget a = MakeTarget(0x11, 1, 1'000);
  ExternalTarget b = MakeTarget(0x22, 1, 1'000);
  b.joints.q[0] = 999.0;
  CHECK(catalog.Offer(a, 1'000) == ExternalOfferResult::Accepted);
  CHECK(catalog.Offer(b, 1'000) == ExternalOfferResult::Accepted);
  CHECK(catalog.size() == 2);

  ExternalSourceView latest;
  CHECK(catalog.LatestFor(b.producer_id, 1'100, &latest));
  CHECK(SameTarget(latest.target, b));
  CHECK(catalog.LatestFor(a.producer_id, 1'100, &latest));
  CHECK(SameTarget(latest.target, a));

  // There is no global fallback: an identity never seen is unavailable even
  // while other sources are perfectly fresh.
  const Id unseen = MakeId(0x77);
  CHECK(!catalog.LatestFor(unseen, 1'100, &latest));
  return 0;
}

}  // namespace

int main() {
  CHECK(TwoConcurrentSources() == 0);
  CHECK(ExpiryAndReplay() == 0);
  CHECK(DuplicatesAndOrder() == 0);
  CHECK(InvalidSamples() == 0);
  CHECK(RuntimeAndLayoutMismatch() == 0);
  CHECK(CapacityOverflow() == 0);
  CHECK(SelectedUnaffectedByLaterSource() == 0);
  CHECK(OverflowFenceTracksOmittedDeadline() == 0);
  CHECK(PressureFenceIsBounded() == 0);
  CHECK(ReapDoesNotRemoveFutureSample() == 0);
  CHECK(PredicateSelection() == 0);
  CHECK(FullIdentities() == 0);
  std::cout << "[external_source_catalog_test] all catalog cases passed\n";
  return 0;
}
