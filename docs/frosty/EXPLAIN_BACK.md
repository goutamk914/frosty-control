# Explain it back (before judging)

Each student answers these **out loud or in writing, in their own words, without reading the code or docs**.
A mentor marks each answer ✔ (complete and correct), ~ (partly) or ✘ (missing or wrong), and writes down the gap.
This file holds questions and the points a complete answer must cover. It does **not** hold model answers to
memorise. Teach the gaps, then ask again.

## Shared

1. What is a "frame" here? Name the field, robot and camera frames. Which way is positive heading? Which way is positive tx?
   *Must cover:* inches, radians CCW; robot +x forward, +y left; tx positive means right, so bearing = −tx.
2. Why can't we use the Limelight's own timestamp, or `getControlHubTimeStampNanos`, for control?
   *Must cover:* different clocks; the second one is wall-clock based.
3. How do we estimate when an image was captured? Why count latency only once?
4. What does "only one owner per actuator" prevent? What happens when the driver releases LT?
5. Why does an uncalibrated feature refuse to turn on? Where do you see the reason?

## Project 1

6. List every condition that must hold before the stopper opens, and why each one matters.
7. How does the code decide READY vs MOVING vs UNKNOWN vs LOST? Why is a missed frame not a tip?
8. What happens if the HIVE tips while the stopper is open? Can we stop a ball that is already past the stopper?
9. What is the difference between a feed command, a flywheel dip and a scored ball? Which one does the software claim?
10. What does "confidence" mean in this code? Is it a probability?
11. What results would make us keep the feature? What would make us turn it off?

## Project 2

12. Why does ball height matter when turning a camera angle into a floor position?
13. Why is a detection placed on the field using the pose at capture time?
14. Walk through how the selector chooses a ball, and why it doesn't switch for tiny score changes.
15. What does Pedro do in this project, and what did we build?
16. Why can't Frosty claim a pickup today? What would count as confirmed acquisition?
17. What happens when the time budget runs out, the camera goes stale, or a big localization correction arrives?
18. Why do we keep held-out layouts?

## Project 3

19. Why are BIOBUZZ tags not fixed landmarks? When do we allow ourselves to use them?
20. Why compare the camera fix with odometry at capture time, not now?
21. What are the gate's rejection reasons? Pick three and explain each.
22. What is the difference between a routine update and a relocalization?
23. Why is there no heading correction right now?
24. What is "ground truth" in our validation? Why can't the fused estimate be its own truth?
25. What does `follower.setPose` actually change on the Pinpoint?

## Gap log (fill in)

| Student | Question | Mark | Gap to teach | Re-check date |
|---|---|---|---|---|
| | | | | |
