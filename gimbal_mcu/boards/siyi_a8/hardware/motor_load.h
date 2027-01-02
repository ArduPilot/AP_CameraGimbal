// How long the A8 mini's motors may work hard. core/motor_load.h has the rule.
//
// Stock: function 0x0802EE30 of 0.4.9, run in an emulator. From rest, at 2 V or more on any axis, it goes to neutral
// after 113971 ms and off after 173971 ms. Its own counter forgets everything within 4 s of rest, so a
// motor that is started again and again never trips it. Ours turns back no faster than it ran.
// Bench: half of stock's times, and the step above 3 V. Source: the heat model in this folder on branch
// gimbal-mcu-thermal (README.md, "Answers"). At 5 V, 87 s passes a limit in 20 % of its samples and 10 s in
// 0.3 %. The motor resistance behind that is a guess until it is measured.
// Stock's fast rule, above 4.5 V for 0.25 s, is in core/stabiliser.cpp and holds in both.
#pragma once

// Include core/profile.h first. Builds reach it by different paths.

namespace Siyi_A8 {

constexpr Gimbal::Motor_Load_Rules MOTOR_LOAD = {
    1.9f, 3.0f, 2.0f,                 // hot, strong and reduced, V. Stock also answers overload with 2 V
    // neutral, off, and time above strong, us
    {57000000, 87000000, 10000000},   // bench
    {113971000, 173971000, 0},        // flight: stock's times, and no such step in stock
};

}  // namespace Siyi_A8
