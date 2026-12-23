#pragma once
// Separate laboratory prototype. Ordinary Arduino IDE compilation enables
// the two-Hall Sleep path; this is NOT electrical/hardware verification.
#ifndef FULL_AUTO_PROTOTYPE
#define FULL_AUTO_PROTOTYPE 1
#endif
#if FULL_AUTO_PROTOTYPE != 0 && FULL_AUTO_PROTOTYPE != 1
#error "FULL_AUTO_PROTOTYPE must be 0 or 1"
#endif
#ifndef SF_TWO_HALL_POLICY
#define SF_TWO_HALL_POLICY 1
#endif
#ifndef SF_TWO_HALL_BENCH_SLEEP
#define SF_TWO_HALL_BENCH_SLEEP FULL_AUTO_PROTOTYPE
#endif
#ifndef SF_TWO_HALL_ACK_UNDETECTABLE_FAULTS
#define SF_TWO_HALL_ACK_UNDETECTABLE_FAULTS FULL_AUTO_PROTOTYPE
#endif
#ifndef SF_TWO_HALL_DEPLOYMENT_READY
#define SF_TWO_HALL_DEPLOYMENT_READY 0
#endif
#if SF_TWO_HALL_DEPLOYMENT_READY
#error "DEPLOYMENT BLOCKED: two HIGH inputs cannot distinguish dock from open D0/power-loss pull-up faults"
#endif
#if SF_TWO_HALL_BENCH_SLEEP && (!SF_TWO_HALL_POLICY || !SF_TWO_HALL_ACK_UNDETECTABLE_FAULTS)
#error "Bench sleep requires explicit acknowledgement of undetectable input faults"
#endif
#define SF_DOCK_SLEEP_PATH (SF_TEST_SLEEP_VERIFIED || SF_TWO_HALL_BENCH_SLEEP)
// Electrical evidence gates, not a substitute for measured interfaces.
// User-reported component bench, 2026-11-23: DO supplied at 3.3V,
// both Hall inputs HIGH with magnet, INPUT_PULLUP; SS8050 GPIO HIGH = LED ON.
// Integrated close/wake and independent proof wiring remain UNVERIFIED/OFF.
#ifndef SF_TEST_HALL_VERIFIED
#define SF_TEST_HALL_VERIFIED 1
#endif
#ifndef SF_TEST_LED_VERIFIED
#define SF_TEST_LED_VERIFIED 1
#endif
#ifndef SF_TEST_HALL1_MAGNET_LEVEL
#define SF_TEST_HALL1_MAGNET_LEVEL 1
#endif
#ifndef SF_TEST_HALL2_MAGNET_LEVEL
#define SF_TEST_HALL2_MAGNET_LEVEL 1
#endif
#ifndef SF_TEST_HALL_USE_PULLUP
#define SF_TEST_HALL_USE_PULLUP 1
#endif
#if SF_TEST_HALL_USE_PULLUP != 0 && SF_TEST_HALL_USE_PULLUP != 1
#error "Hall pull-up option must be 0 or 1 and match the tested 3.3V DO interface"
#endif
#ifndef SF_TEST_LED_ON_LEVEL
#define SF_TEST_LED_ON_LEVEL 1
#endif
#if SF_TEST_HALL_VERIFIED && ((SF_TEST_HALL1_MAGNET_LEVEL != 0 && SF_TEST_HALL1_MAGNET_LEVEL != 1) || (SF_TEST_HALL2_MAGNET_LEVEL != 0 && SF_TEST_HALL2_MAGNET_LEVEL != 1))
#error "Hall requires measured logic levels AFTER electrical interface"
#endif
#if SF_TEST_LED_VERIFIED && SF_TEST_LED_ON_LEVEL != 0 && SF_TEST_LED_ON_LEVEL != 1
#error "LED requires measured PWM polarity, logic compatibility and default OFF"
#endif
#if SF_TWO_HALL_BENCH_SLEEP && (!SF_TEST_HALL_VERIFIED || !SF_TEST_LED_VERIFIED || SF_TEST_HALL1_MAGNET_LEVEL!=1 || SF_TEST_HALL2_MAGNET_LEVEL!=1 || !SF_TEST_HALL_USE_PULLUP)
#error "Two-Hall bench profile requires tested 3.3V HIGH-magnet/pull-up interfaces"
#endif
#if SF_TWO_HALL_POLICY && SF_TEST_SLEEP_VERIFIED
#error "Do not mark hardware Sleep VERIFIED for the two-Hall experiment; use the explicit bench profile"
#endif
// Independent dock authorization AND Hall supply health are required to close.
#ifndef SF_TEST_DOCK_AUTH_VERIFIED
#define SF_TEST_DOCK_AUTH_VERIFIED 0
#endif
#ifndef SF_TEST_DOCK_AUTH_PIN
#define SF_TEST_DOCK_AUTH_PIN -1
#endif
#ifndef SF_TEST_DOCK_AUTH_LEVEL
#define SF_TEST_DOCK_AUTH_LEVEL -1
#endif
#ifndef SF_TEST_HALL_POWER_VERIFIED
#define SF_TEST_HALL_POWER_VERIFIED 0
#endif
#ifndef SF_TEST_HALL_POWER_PIN
#define SF_TEST_HALL_POWER_PIN -1
#endif
#ifndef SF_TEST_HALL_POWER_LEVEL
#define SF_TEST_HALL_POWER_LEVEL -1
#endif
#ifndef SF_TEST_RADIO_CLOSE_VERIFIED
#define SF_TEST_RADIO_CLOSE_VERIFIED 0
#endif
#ifndef SF_TEST_WAKE_VERIFIED
#define SF_TEST_WAKE_VERIFIED 0
#endif
#ifndef SF_TEST_SLEEP_VERIFIED
#define SF_TEST_SLEEP_VERIFIED 0
#endif
// Approved for software validation only. A native build may not enable reset.
#ifndef SF_TEST_RADIO_RESET_MODEL
#define SF_TEST_RADIO_RESET_MODEL 0
#endif
#ifndef SF_TEST_NVS_PROVISION_BENCH
#define SF_TEST_NVS_PROVISION_BENCH 0
#endif
#if SF_TEST_NVS_PROVISION_BENCH && (SF_TEST_HALL_VERIFIED || SF_TEST_LED_VERIFIED || SF_TEST_DOCK_AUTH_VERIFIED || SF_TEST_HALL_POWER_VERIFIED || SF_TEST_RADIO_CLOSE_VERIFIED || SF_TEST_WAKE_VERIFIED || SF_TEST_SLEEP_VERIFIED || SF_TEST_RADIO_RESET_MODEL)
#error "NVS maintenance requires all hardware and radio reset gates OFF"
#endif
#if SF_TEST_RADIO_RESET_MODEL && !defined(SAFE_FISHER_HOST_TEST)
#error "Radio reset recovery is HOST ONLY; hardware validation not approved"
#endif
#define SF_TEST_HALL1_PIN 4
#define SF_TEST_HALL2_PIN 6
#define SF_TEST_LED_PIN 47
// No proof GPIO is selected automatically; candidate pins need wiring review.
// V4.3 P4 routes 15/16; they also reach OLED P2 pins 7/5. Inspect the
// daughterboard and disable external XTAL32K use before assigning these pins.
// 1/3 remain candidates only; ADC/strap review is still required for them.
#define SF_TEST_FREE_PROOF_PIN(p) ((p)==1 || (p)==3 || (p)==15 || (p)==16 || (p)==37 || (p)==41 || (p)==48)
#if SF_TEST_DOCK_AUTH_VERIFIED && (!SF_TEST_FREE_PROOF_PIN(SF_TEST_DOCK_AUTH_PIN) || (SF_TEST_DOCK_AUTH_LEVEL!=0 && SF_TEST_DOCK_AUTH_LEVEL!=1))
#error "Dock authorization needs a separately reviewed pin and measured polarity"
#endif
#if SF_TEST_HALL_POWER_VERIFIED && (!SF_TEST_FREE_PROOF_PIN(SF_TEST_HALL_POWER_PIN) || (SF_TEST_HALL_POWER_LEVEL!=0 && SF_TEST_HALL_POWER_LEVEL!=1))
#error "Hall supply health needs a separately reviewed pin and measured polarity"
#endif
#if SF_TEST_DOCK_AUTH_VERIFIED && SF_TEST_HALL_POWER_VERIFIED && SF_TEST_DOCK_AUTH_PIN==SF_TEST_HALL_POWER_PIN
#error "Independent dock and supply evidence cannot silently share a GPIO"
#endif
#if SF_TEST_SLEEP_VERIFIED && (!SF_TEST_HALL_VERIFIED || !SF_TEST_LED_VERIFIED || !SF_TEST_DOCK_AUTH_VERIFIED || !SF_TEST_HALL_POWER_VERIFIED || !SF_TEST_RADIO_CLOSE_VERIFIED || !SF_TEST_WAKE_VERIFIED)
#error "Integrated sleep requires all electrical, cutoff, LED and wake evidence"
#endif
// This S3 EXT1 circuit uses a common wake level and monitors loss of proof too.
#if SF_TEST_SLEEP_VERIFIED && (SF_TEST_HALL1_MAGNET_LEVEL!=0 || SF_TEST_HALL2_MAGNET_LEVEL!=0 || SF_TEST_DOCK_AUTH_LEVEL!=0 || SF_TEST_HALL_POWER_LEVEL!=0 || SF_TEST_DOCK_AUTH_PIN>21 || SF_TEST_HALL_POWER_PIN>21)
#error "Reviewed EXT1 circuit must wake ANY_HIGH on RTC Hall/dock/supply pins"
#endif

