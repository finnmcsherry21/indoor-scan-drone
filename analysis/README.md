# Analysis scripts
Results and discussion: [docs/ENGINEERING_ANALYSIS.md](../docs/ENGINEERING_ANALYSIS.md).

    pip install numpy scipy matplotlib gmsh pypardiso
    python drone_fea.py ../CAD/Parts/P_Frame_Main.step rev5 2.6 fea_rev5.json 70.88 60.45 19.90
    python drone_fea.py frame_rev4.step rev4 2.6 fea_rev4.json 85.50 72.07 21.95
    python drone_perf.py ../docs

Arguments: STEP file, tag, mesh size (mm), output, sliced frame grams, frame CAD volume (cm3), sliced tray grams. The two
fea runs write .npz files that drone_perf.py needs for the stress plot; they are large, so they are not in git.
