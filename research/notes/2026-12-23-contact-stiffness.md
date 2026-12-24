# Soft contacts made real litter impossible to grip (SIM ONLY, scratch check)

`grasp_bench` v1 used MuJoCo's default contact settings (`solref` 0.02 s). Contact stiffness scales
with the object's mass, so a 13.5 g can was so soft that the jaws sank about 10 mm into it and it was
pressed 8 mm into the floor. Nothing could be held, at any friction. The v1 grasp scores, and
the "4 of 280" quoted on Dec 23, say nothing about the real gripper. Do not cite them.

Settings used here: `solref` 0.004 1, `solimp` 0.95 0.99 0.001 0.5 2 on every geom, 2 ms step; arm base
0.267 m, shelf 0.2005 m, real shelf size; gripper command never reset to the measured value;
straight down, true yaw known, no aim error unless stated. TUNE seeds only. Grasp height, side
gap and opening were picked per object from 18 combinations at friction 0.8 on 5 seeds. The
best opening was 100 (100 degrees) for all, tip 12 to 30 mm up, 12 mm gap to the fixed finger.

Held out of 10, by friction between jaw and object:

| Object | 0.2 | 0.3 | 0.4 | 0.5 | 0.6 | 0.8 | 1.0 |
|---|---|---|---|---|---|---|---|
| can lying | 0 | 0 | 0 | 4 | 7 | 8 | 10 |
| can crushed | 1 | 2 | 1 | 4 | 7 | 8 | 10 |
| bottle lying | 0 | 0 | 0 | 6 | 9 | 10 | 9 |
| paper cup | 2 | 4 | 7 | 8 | 9 | 9 | 8 |
| paper ball | 0 | 0 | 0 | 0 | 6 | 6 | 10 |
| can upright | 0 | 0 | 0 | 0 | 1 | 1 | 1 |
| flat wrapper | 0 | 0 | 0 | 0 | 0 | 0 | 0 |

Held out of 10, by aim error at friction 0.8:

| Object | 5 mm | 10 mm | 15 mm | 20 mm |
|---|---|---|---|---|
| can lying | 7 | 4 | 4 | 3 |
| can crushed | 7 | 3 | 2 | 1 |
| bottle lying | 9 | 3 | 3 | 1 |
| paper ball | 4 | 1 | 0 | 0 |

- The benchmark's own random cases (friction 0.3 to 1.2, part-full cans, no aim error): 63 of 140 held,
  130 in reach.
- Lying can, friction 0.8: v1 contacts 0 of 10, these 8 of 10, twice as stiff with a 1 ms step 9 of 10. At
  friction 0.3 all three give 0 of 10.
- Why friction matters: the moving jaw is hinged, so wide objects are squeezed by two faces that are not
  parallel. From the jaw meshes, a 66 mm can near the floor is held at about 50 degrees, against
  about 15 degrees or less for most 20 to 40 mm objects.

Ten trials per cell is thin (8 of 10 has a 95 percent interval of 0.49 to 0.94). Objects are rigid here.
