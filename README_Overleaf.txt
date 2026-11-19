AE 352 Fall 2026 | Quadcopter Preliminary Report
=================================================

1. In Overleaf choose New Project > Upload Project and select
   AE352_Overleaf_Preliminary_Project.zip.
2. Set the compiler to pdfLaTeX and ensure main.tex is the root document.
3. In main.tex, change \newcommand{\teamnumber}{XX} to the actual team number.
4. Replace Henry [surname to confirm] and verify the contributions listed
   under the team-contributions section.
5. Publish the team code to a real GitHub repository, confirm Andrew's work
   attribution and code provenance, then replace the highlighted RR5 pending
   note with its actual URL.
6. Re-run the numerical plots using Python 3 with numpy, scipy, matplotlib:
        python ae352_simulate.py
   The output plots and numeric JSON will appear in figures/.
7. Confirm the unverified model parameters: actual motor revision, k_f, k_m,
   rotor inertia, frame/motor fit, component masses, and battery allowance.
8. Recompile and export. Use EXACT assignment filename:
       Team <actual-number> Preliminary Report.pdf
   Upload by November 21, 2026, 11:59 p.m. Central Time, both to Gradescope
   and the linked class Google Drive folder.

The report currently passes pdfLaTeX compilation in a minimal local TeX
environment and contains 10 pages, 11pt single-spaced body text, 4 actual
simulation figures, and the complete corrected mathematical model.

Detailed engineering corrections, requirements, and unsettled assumptions
are described in AE352_Corrections_and_Submission_Checklist.md.

Important: The local prototype is a new reference solver, not evidence that
the team's original software was tested. Respect the AE352 course syllabus
AI/SI policy and any required disclosure when incorporating it.
