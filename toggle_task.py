#!/usr/bin/env python3
"""
Task Toggle Script for MuJoCo MPC

Usage:
    python toggle_task.py --dir task_directory [--enable | --disable]

This script toggles task activation by commenting/uncommenting:
1. Task entries in CMakeLists.txt
2. Task registration in tasks.cc
"""

import argparse
import os
import sys
import re


def toggle_cmake(task_dir, filename, base_path, enable=None):
    """Toggle task source files in CMakeLists.txt."""
    cmake_file = os.path.join(base_path, "mjpc", "CMakeLists.txt")
    
    if not os.path.exists(cmake_file):
        print(f"✗ Error: {cmake_file} not found!")
        return False
    
    with open(cmake_file, 'r') as f:
        lines = f.readlines()
    
    # Patterns to find
    cc_pattern = f'{filename}.cc'
    h_pattern = f'{filename}.h'
    
    new_lines = []
    changed_count = 0
    
    for line in lines:
        # Check if this line contains our task
        if task_dir in line and (cc_pattern in line or h_pattern in line):
            stripped = line.strip()
            
            # Check current state
            is_commented = stripped.startswith('#')
            
            # Decide what to do
            if enable is True and is_commented:
                # Uncomment
                new_line = line.replace('# ', '', 1)
                print(f"  ✓ Enabled: {stripped}")
                changed_count += 1
                new_lines.append(new_line)
            elif enable is False and not is_commented:
                # Comment
                indent = len(line) - len(line.lstrip())
                new_line = ' ' * indent + '# ' + line.lstrip()
                print(f"  ✓ Disabled: {stripped}")
                changed_count += 1
                new_lines.append(new_line)
            elif enable is None:
                # Toggle
                if is_commented:
                    new_line = line.replace('# ', '', 1)
                    print(f"  ✓ Enabled: {stripped}")
                else:
                    indent = len(line) - len(line.lstrip())
                    new_line = ' ' * indent + '# ' + line.lstrip()
                    print(f"  ✓ Disabled: {stripped}")
                changed_count += 1
                new_lines.append(new_line)
            else:
                # Already in desired state
                new_lines.append(line)
        else:
            new_lines.append(line)
    
    if changed_count == 0:
        print(f"  ⚠ No changes needed in CMakeLists.txt")
        return False
    
    # Write back
    with open(cmake_file, 'w') as f:
        f.writelines(new_lines)
    
    print(f"✓ Updated CMakeLists.txt ({changed_count} changes)")
    return True


def toggle_tasks_cc(task_dir, filename, base_path, enable=None):
    """Toggle task registration in tasks.cc."""
    tasks_file = os.path.join(base_path, "mjpc", "tasks", "tasks.cc")
    
    if not os.path.exists(tasks_file):
        print(f"✗ Error: {tasks_file} not found!")
        return False
    
    with open(tasks_file, 'r') as f:
        lines = f.readlines()
    
    # Patterns to find
    include_pattern = f'{task_dir}/{filename}.h'
    
    new_lines = []
    changed_count = 0
    
    for line in lines:
        # Check if this line contains our task
        if include_pattern in line or (task_dir.replace('_', '') in line.lower() and 'make_shared' in line):
            stripped = line.strip()
            
            # Check current state
            is_commented = stripped.startswith('//')
            
            # Decide what to do
            if enable is True and is_commented:
                # Uncomment
                new_line = line.replace('// ', '', 1)
                print(f"  ✓ Enabled: {stripped}")
                changed_count += 1
                new_lines.append(new_line)
            elif enable is False and not is_commented:
                # Comment
                indent = len(line) - len(line.lstrip())
                new_line = ' ' * indent + '// ' + line.lstrip()
                print(f"  ✓ Disabled: {stripped}")
                changed_count += 1
                new_lines.append(new_line)
            elif enable is None:
                # Toggle
                if is_commented:
                    new_line = line.replace('// ', '', 1)
                    print(f"  ✓ Enabled: {stripped}")
                else:
                    indent = len(line) - len(line.lstrip())
                    new_line = ' ' * indent + '// ' + line.lstrip()
                    print(f"  ✓ Disabled: {stripped}")
                changed_count += 1
                new_lines.append(new_line)
            else:
                # Already in desired state
                new_lines.append(line)
        else:
            new_lines.append(line)
    
    if changed_count == 0:
        print(f"  ⚠ No changes needed in tasks.cc")
        return False
    
    # Write back
    with open(tasks_file, 'w') as f:
        f.writelines(new_lines)
    
    print(f"✓ Updated tasks.cc ({changed_count} changes)")
    return True


def main():
    parser = argparse.ArgumentParser(
        description='Toggle task activation in MuJoCo MPC',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog='''
Examples:
  # Toggle task (comment if enabled, uncomment if disabled)
  python toggle_task.py --dir box_push
  
  # Enable task (uncomment)
  python toggle_task.py --dir box_push --enable
  
  # Disable task (comment out)
  python toggle_task.py --dir box_push --disable
  
  # Toggle multiple tasks
  python toggle_task.py --dir test_task --enable
  python toggle_task.py --dir box_push --enable
        '''
    )
    
    parser.add_argument('--dir', required=True, help='Task directory name (e.g., box_push or humanoid/tracking)')
    parser.add_argument('--enable', action='store_true', help='Enable (uncomment) the task')
    parser.add_argument('--disable', action='store_true', help='Disable (comment) the task')
    parser.add_argument('--base', default='.', help='Base path to mujoco_mpc repository (default: current directory)')
    
    args = parser.parse_args()
    
    # Validate mutually exclusive options
    if args.enable and args.disable:
        print("✗ Error: Cannot use both --enable and --disable")
        sys.exit(1)
    
    # Determine operation
    enable = None
    if args.enable:
        enable = True
        operation = "Enabling"
    elif args.disable:
        enable = False
        operation = "Disabling"
    else:
        operation = "Toggling"
    
    # Validate base path
    base_path = os.path.abspath(args.base)
    mjpc_path = os.path.join(base_path, 'mjpc')
    if not os.path.exists(mjpc_path):
        print(f"✗ Error: mjpc directory not found at {mjpc_path}")
        print(f"  Make sure you're running this from the mujoco_mpc root directory")
        print(f"  or specify the correct path with --base")
        sys.exit(1)
    
    # Extract filename from directory
    filename = args.dir.split('/')[-1].replace('_', '')
    
    print(f"\n{'='*60}")
    print(f"{operation} MuJoCo MPC task: {args.dir}")
    print(f"{'='*60}\n")
    
    # Toggle in CMakeLists.txt
    print("CMakeLists.txt:")
    cmake_changed = toggle_cmake(args.dir, filename, base_path, enable)
    
    print()
    
    # Toggle in tasks.cc
    print("tasks.cc:")
    tasks_changed = toggle_tasks_cc(args.dir, filename, base_path, enable)
    
    print(f"\n{'='*60}")
    
    if cmake_changed or tasks_changed:
        print("✓ Task toggle complete!")
        print(f"{'='*60}\n")
        print("Next steps:")
        print("1. Rebuild the project:")
        print("   cd build && cmake .. && ninja")
        print("2. Task will appear/disappear in Model dropdown")
    else:
        print("⚠ No changes made")
        print(f"{'='*60}\n")
        print("Task may already be in the desired state or not found")
    
    print()


if __name__ == '__main__':
    main()
