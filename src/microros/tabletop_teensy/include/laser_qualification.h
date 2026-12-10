#pragma once
#include <stdint.h>

struct LaserSample
{
  bool broken;
  bool update_epoch;
  uint32_t onset_us;
};

// edge() runs in the CHANGE ISR. reset() and sample(micros()) run with
// interrupts masked, including the micros() read. Epoch conversion is not
// allowed in the critical section.
class LaserQualification
{
  volatile bool raw_broken = false;
  volatile bool qualified = false;
  volatile uint32_t start_us = 0;
  uint32_t published_onset_us = 0;
  bool seed_epoch = true;

public:
  void begin_observation(bool broken, uint32_t now_us)
  {
    raw_broken = broken;
    qualified = false;
    start_us = now_us;
  }

  void reset(bool broken, uint32_t now_us)
  {
    begin_observation(broken, now_us);
    published_onset_us = now_us;
    seed_epoch = true;
  }

  void edge(bool broken, uint32_t now_us)
  {
    if (raw_broken != broken)
    {
      raw_broken = broken;
      qualified = false;
      if (broken)
        start_us = now_us;
    }
  }

  LaserSample sample(uint32_t now_us, uint32_t threshold_us)
  {
    bool update = seed_epoch;
    seed_epoch = false;
    // Unsigned subtraction handles a rollover during qualification. Once
    // qualified, a break remains unsafe even if held for a full rollover.
    if (raw_broken && !qualified && uint32_t(now_us - start_us) >= threshold_us)
    {
      qualified = true;
      published_onset_us = start_us;
      update = true;
    }
    return {qualified, update, published_onset_us};
  }
};
