#!/usr/bin/env python3
"""Write summary.json and report.html for joint test runs, or combine several runs.
    ros2 run dual_crx_control make_report.py runs/<time>_joint_sine          # regenerate in place
    ros2 run dual_crx_control make_report.py runs/A runs/B [-o compare.html] # one page, several runs
Without -o, a multi-run report goes to runs/<time>_report/report.html.
joint_sine.py and joint_step.py write their own report at the end of each run.
"""
from dual_crx_control.analysis.report import main
if __name__ == '__main__':
    main()
