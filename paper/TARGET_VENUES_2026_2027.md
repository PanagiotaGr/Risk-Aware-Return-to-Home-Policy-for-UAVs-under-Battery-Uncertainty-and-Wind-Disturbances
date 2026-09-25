# Candidate Publication Venues — checked 2026-09-25

This file is time-sensitive. Deadlines and policies must be rechecked immediately before submission.

## ICUAS 2027 — International Conference on Unmanned Aircraft Systems

**Fit:** very strong for the current direction.

The 2027 Call for Papers explicitly emphasizes learning-based perception/navigation/control, online autonomy, real-time applications, regulations/policies/safety, and unmanned aircraft systems.

- Conference: June 14–17, 2027, Fortaleza, Brazil.
- Full-paper deadline: **February 5, 2027**.
- Contributed papers: up to 8 pages, with up to two extra accepted-paper pages for an additional charge.
- Review: blind, at least three qualified reviewers according to the CFP.

Official CFP: https://icuas.com/call-for-papers

Why it fits this repository: the contribution is an online autonomy / contingency-management method for UAS safety with explicit uncertainty and closed-loop evaluation.

**Practical target:** the most natural first submission if the canonical experiments are completed during autumn/winter 2026.

## 2027 IEEE Aerospace Conference

**Fit:** technically relevant, but the current timeline is too compressed.

- Paper deadline: **October 2, 2026**.
- Conference: March 6–13, 2027, Big Sky, Montana.
- The conference emphasizes interdisciplinary aerospace systems and applications.

Official key dates: https://www.aeroconf.org/key-dates

Given the current repository state, rushing the missing benchmark, calibration, figures, and manuscript into one week would reduce scientific quality. Treat this as a scope reference rather than the primary target for this paper cycle.

## Journal of Intelligent & Robotic Systems (JINT)

**Fit:** strong if the paper is framed as autonomous-system decision making and risk-aware recovery.

The journal has an explicit special section on Unmanned Systems and publishes contemporary work on uncertainty-aware aerial-robot planning and UAV autonomy.

Journal page: https://link.springer.com/journal/10846

This venue becomes more attractive after adding a second truth model, SIL/HIL, or more realistic validation.

## Drones

**Fit:** strong UAV-specific journal fit.

The journal scope explicitly includes UAV autonomy, mission planning, control, navigation, power supply, meteorology, and safety-related unmanned-platform development. Its author guidance asks for scientifically sound, reproducible experiments and encourages raw-data availability.

Aims & Scope: https://www.mdpi.com/journal/drones/about

A journal submission here should ideally contain stronger validation than the initial controlled low-order simulation, for example PX4/Gazebo or flight-log replay. Check APC/funding arrangements before choosing this route.

## Aerospace Science and Technology

**Fit:** relevant but ambitious.

The journal scope includes decision aid, flight mechanics, navigation/guidance/control, robotics and intelligent systems, and aerospace systems.

Journal scope: https://www.elsevier.com/subject/space-research-astronomy-and-astrophysics/journals

For this venue, the current low-order simulation alone is unlikely to be the strongest presentation. A platform-informed energy model and external/SIL/flight validation would materially improve the submission.

## IEEE Access

**Fit:** broad, applications-oriented fallback/alternative journal.

IEEE Access covers multidisciplinary and applications-oriented IEEE research and requires experiments/statistics to be performed to a high technical standard. It is continuous rather than tied to a conference deadline.

About: https://ieeeaccess.ieee.org/about/
Author criteria: https://ieeeaccess.ieee.org/authors/preparing-your-article/

The paper still needs a clear technical contribution; broad scope should not be used as a substitute for a strong novelty/evidence story.

## Submission strategy

The repository should be developed around **one scientific paper**, not written differently for every venue.

A sensible sequence is:

- build the study to ICUAS-quality by February 2027;
- if conference submission is chosen, do not simultaneously submit the same manuscript to a journal;
- a later journal extension must add substantial new evidence/methodology and cite the conference version;
- if stronger external validation becomes available before submission, a journal-first route becomes more plausible.
