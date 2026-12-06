# Sources for horizon-aware and fail-safe planning, and paired binary outcomes

This note collects primary sources named in `DESIGN.md` §11.3. It records the claim each source supports and the boundary that should be respected when citing it. These references do not by themselves validate this repository's planner or safety claims.

## 1. Freezing in reciprocal crowd navigation

**Trautman, P. & Krause, A. (2010).** “Unfreezing the robot: Navigation in dense, interacting crowds.” *2010 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)*, pp. 797–803. DOI: [10.1109/IROS.2010.5654369](https://doi.org/10.1109/IROS.2010.5654369). [IEEE Xplore record](https://ieeexplore.ieee.org/document/5654369). [Author publication page and PDF](https://las.inf.ethz.ch/bibtexbrowser.php?bib=laspub.bib&key=trautman10unfreezing).

**Useful location:** the discussion and Figure 2, especially the comparison between growing prediction uncertainty and the perfect-prediction case (conference pages 798–800 in the paper copy).

**What it supports:** the paper studies the “freezing robot” failure in dense, interacting crowds and shows how uncertainty in future motion can interact with conservative reciprocal collision avoidance.

**Citation boundary:** do not summarize it as “longer horizon uncertainty alone causes freezing.” The paper also reports freezing under perfect prediction; its proposed remedy concerns coordinated/cooperative collision avoidance. It is a useful analogy for the failure mode, not a direct result about this highway merge planner.

## 2. Fail-safe motion planning with an emergency maneuver

**Magdici, S. & Althoff, M. (2016).** “Fail-Safe Motion Planning of Autonomous Vehicles.” *2016 IEEE 19th International Conference on Intelligent Transportation Systems (ITSC)*, pp. 452–458. DOI: [10.1109/ITSC.2016.7795594](https://doi.org/10.1109/ITSC.2016.7795594). [TUM publication record](https://portal.fis.tum.de/de/publications/fail-safe-motion-planning-of-autonomous-vehicles/). [Author-hosted paper PDF](https://archive.air.cit.tum.de/2018/Main/Publications/Magdici2016.pdf).

**Useful location:** the fail-safe motion-planning method and emergency-maneuver illustrations in §III and Figs. 3–4 (paper pages 454–456).

**What it supports:** the planner keeps an emergency maneuver available while checking possible motions against conservative/over-approximated obstacle occupancy; when no normal feasible maneuver remains, the emergency behavior is used.

**Citation boundary:** this is a specific emergency-trajectory construction with its own assumptions and set representations. Do not reduce it to an unqualified “one scalar escape-available bit proves safety.”

## 3. Computationally efficient fail-safe trajectory planning

**Pek, C. & Althoff, M. (2018).** “Computationally Efficient Fail-Safe Trajectory Planning for Self-Driving Vehicles Using Convex Optimization.” *2018 IEEE 21st International Conference on Intelligent Transportation Systems (ITSC)*, pp. 1447–1454. DOI: [10.1109/ITSC.2018.8569425](https://doi.org/10.1109/ITSC.2018.8569425). [TU Delft publication record](https://research.tudelft.nl/en/publications/computationally-efficient-fail-safe-trajectory-planning-for-self-/). [TUM-hosted paper PDF](https://mediatum.ub.tum.de/doc/1454226/document.pdf).

**Useful location:** the paper's problem formulation and occupancy/reachable-set discussion (PDF pages around 2–3, conference pages 1448–1450), plus the stated scope around terminal safe-state verification.

**What it supports:** a computationally efficient method for planning collision-free evasive/fail-safe trajectories in a self-driving setting. It is relevant to maintaining an available evasive option while selecting nominal motion.

**Citation boundary:** the paper explicitly distinguishes its trajectory-planning focus from checking that every fail-safe trajectory ends in a safe terminal state; a terminal safe region can be added. Cite it for fail-safe trajectory planning, not as proof that the particular “escape always available” check proposed here is sufficient on its own.

## 4. Paired binary proportions: equivalence versus non-inferiority

**Tango, T. (1998).** “Equivalence test and confidence interval for the difference in proportions for the paired-sample design.” *Statistics in Medicine*, 17(8), 891–908. DOI: [10.1002/(SICI)1097-0258(19980430)17:8%3C891::AID-SIM780%3E3.0.CO;2-B](https://doi.org/10.1002/%28SICI%291097-0258%2819980430%2917%3A8%3C891%3A%3AAID-SIM780%3E3.0.CO%3B2-B). [Wiley record](https://onlinelibrary.wiley.com/doi/abs/10.1002/%28SICI%291097-0258%2819980430%2917%3A8%3C891%3A%3AAID-SIM780%3E3.0.CO%3B2-B). [PubMed record](https://pubmed.ncbi.nlm.nih.gov/9595618/).

**What it supports:** paired/matched-proportion inference for binary outcomes, a one-sided test, and confidence-interval construction. The abstract defines its equivalence condition as not more than a specified margin inferior, so it is relevant to non-inferiority questions.

**Citation boundary:** this is an **equivalence** paper, not by itself a complete non-inferiority protocol. A non-inferiority claim needs a predeclared margin, direction, and an appropriate paired-data test. `DESIGN.md` §9.7 currently specifies exact McNemar tests for binary outcomes and requires discordant-pair counts; Tango should not silently replace that requirement.

## Relevance to this project

- Trautman & Krause gives a useful cautionary analogy for conservative motion selection under uncertain interacting traffic. The team's own hypothesis still needs to be tested through the declared §9.5 trade-off graph and §9.6 diagnostics.
- Magdici & Althoff and Pek & Althoff support fail-safe motion-planning concepts, but their reachability, occupancy, and terminal-state assumptions must be compared with the team's existing planner before proposing an implementation.
- Tango supports paired binary-proportion methodology, while the team's specified analysis remains the exact McNemar test in `DESIGN.md` §9.7. If the team wants non-inferiority language, the margin and test need explicit owner approval.
