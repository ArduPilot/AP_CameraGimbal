*** Settings ***
Library    scenarios.py
Test Timeout    4 minutes

*** Test Cases ***
cold_and_warm_boot
    Check Diagnostic    cold_and_warm_boot

thousand_interrupts
    Check Diagnostic    thousand_interrupts

sample_age_boundary
    Check Diagnostic    sample_age_boundary

missed_deadline
    Check Diagnostic    missed_deadline

negative_controls
    Check Diagnostic    negative_controls

permanent_inhibit
    Check Diagnostic    permanent_inhibit
