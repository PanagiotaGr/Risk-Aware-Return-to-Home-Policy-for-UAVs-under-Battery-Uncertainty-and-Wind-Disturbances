# Recovery transition energy experiment

In strict SITL run 50063229195 the guard selected RETURN_HOME_DIRECT at
184.984 m, SoC 0.66889, p=1, and 1.32189 Wh modeled remaining energy after
return. The probe observed AUTO_RTL after the decision. Two seconds later,
at 204.931 m, the modeled residual fell to 0.45908 Wh, below the unchanged
0.5 Wh minimum, and the executor published EMERGENCY_LAND. PX4 disarmed
after landing but the probe did not observe disarm at home.

A model-conditional transition allowance charges energy for continued motion
at the measured horizontal ground velocity over a configured horizon, plus
any positive increment in nominal home-return energy. It is added to the
existing continuation buffer, not deducted from recovery reserve. The
existing chance constraint, recovery eligibility and emergency escalation
remain intact. The optional horizon defaults to zero. A 3 s horizon is a
diagnostic assumption based on the observed 2 s transition and decision
period, not a measured upper bound. Only the high-risk SITL config enables it.
The 2D nominal forecast omits vertical motion, actuator limits, battery
transients, wind realization uncertainty and actual handover dynamics.
Invalid velocity in SITL uses the existing telemetry abort latch when armed;
elsewhere it prevents a new modeled decision.
No change to the strict probe or PX4 emergency behavior. No claim of
successful full RTL, SLAM, or real flight until independent evidence exists.
