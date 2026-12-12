#include <cassert>
#include <initializer_list>
#include "laser_qualification.h"

int main()
{
  LaserQualification laser;
  const uint32_t threshold = 1000;
  laser.reset(false, 17);
  LaserSample first = laser.sample(23, threshold);
  assert(!first.broken && first.update_epoch && first.onset_us == 17);

  // New edge immediately after a timer read: the already-returned sample
  // cannot acquire the later onset, or underflow its age to ~72 minutes.
  laser.edge(true, 24);
  assert(!first.broken && first.onset_us == 17);
  auto early = laser.sample(24, threshold);
  assert(!early.broken && !early.update_epoch);
  assert(!laser.sample(1023, threshold).broken);
  laser.edge(false, 1023);
  auto glitch = laser.sample(1100, threshold);
  assert(!glitch.broken && !glitch.update_epoch && glitch.onset_us == 17);

  // Both threshold inclusion and the published edge survive micros() wrap.
  const uint32_t start = UINT32_MAX - 500;
  laser.edge(true, start);
  assert(!laser.sample(start + 999, threshold).broken);
  auto held = laser.sample(start + 1000, threshold);
  assert(held.broken && held.update_epoch && held.onset_us == start);
  // An uninterrupted break must not briefly clear after a full rollover.
  auto rollover = laser.sample(start + 1, threshold);
  assert(rollover.broken && !rollover.update_epoch && rollover.onset_us == start);

  laser.edge(false, 8500);
  laser.edge(true, 8600);
  auto next = laser.sample(8601, threshold);
  assert(!next.broken && !next.update_epoch && next.onset_us == start);
  auto confirmed = laser.sample(9600, threshold);
  assert(confirmed.broken && confirmed.update_epoch && confirmed.onset_us == 8600);

  // A high pin observed before and after a detached-ISR interval is not
  // evidence that it was continuously high throughout that interval.
  laser.begin_observation(true, 30000);
  assert(!laser.sample(30001, threshold).broken);
  assert(laser.sample(31000, threshold).onset_us == 30000);

  // Distinguish lost host callbacks from lost firmware sampling. Both
  // scenarios finish with the beam clear; only an observed, qualified
  // break updates the saved onset. Exercise the actual ISR/tick logic.
  LaserQualification clear, host_gap, tick_gap;
  for (auto *state : {&clear, &host_gap, &tick_gap})
  {
    state->reset(false, 17);
    assert(state->sample(10000, threshold).update_epoch);
  }
  host_gap.edge(true, 50000);
  tick_gap.edge(true, 50000);
  for (uint32_t t = 60000; t < 200000; t += 10000)
    assert(host_gap.sample(t, threshold).broken);
  host_gap.edge(false, 200000);
  tick_gap.edge(false, 200000); // both edges seen; no intervening sample()

  // Even a full additional second of fresh clear samples cannot recover
  // the missed 150 ms break. This is not evidence of a real rig failure.
  for (uint32_t t = 260000; t <= 1260000; t += 10000)
  {
    const auto a = clear.sample(t, threshold);
    const auto b = host_gap.sample(t, threshold);
    const auto c = tick_gap.sample(t, threshold);
    assert(!a.broken && !b.broken && !c.broken);
    assert(b.onset_us == 50000);
    assert(a.onset_us == c.onset_us && a.update_epoch == c.update_epoch);
  }
}
