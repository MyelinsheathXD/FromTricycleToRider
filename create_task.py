#!/usr/bin/env python3
"""
Automated Task Creation Script for MuJoCo MPC

Usage:
    python create_task.py --name MyTask --namespace mytask --dir my_task

This script automates the creation of a new task by:
1. Creating the task directory structure
2. Generating header (.h) and implementation (.cc) files
3. Creating XML task files (task.xml and model.xml)
4. Updating tasks.cc to register the new task
"""

import argparse
import os
import sys
from pathlib import Path


HEADER_TEMPLATE = '''// Copyright {year} DeepMind Technologies Limited
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef MJPC_TASKS_{DIR_UPPER}_{FILE_UPPER}_H_
#define MJPC_TASKS_{DIR_UPPER}_{FILE_UPPER}_H_

#include <string>

#include <mujoco/mujoco.h>
#include "mjpc/task.h"

namespace mjpc {{
{namespace_start}class {class_name} : public Task {{
 public:
  std::string Name() const override;
  std::string XmlPath() const override;
  std::string XmlPath2() const override;

  class ResidualFn : public BaseResidualFn {{
   public:
    explicit ResidualFn(const {class_name}* task) : BaseResidualFn(task) {{}}
    
    // ------- Residuals for {task_name} task ------
    //   Number of residuals: {num_residuals}
    //     Residual (0): TODO - describe residual
    //     Residual (1): TODO - describe residual
    //     Residual (2): control cost
    // ------------------------------------------
    void Residual(const mjModel* model, const mjData* data,
                  double* residual) const override;
  }};

  {class_name}() : residual_(this) {{}}

 protected:
  std::unique_ptr<mjpc::ResidualFn> ResidualLocked() const override {{
    return std::make_unique<ResidualFn>(this);
  }}
  ResidualFn* InternalResidual() override {{ return &residual_; }}

 private:
  ResidualFn residual_;
}};
{namespace_end}
}}  // namespace mjpc

#endif  // MJPC_TASKS_{DIR_UPPER}_{FILE_UPPER}_H_
'''

IMPLEMENTATION_TEMPLATE = '''// Copyright {year} DeepMind Technologies Limited
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "mjpc/tasks/{task_dir}/{filename}.h"

#include <string>

#include <mujoco/mujoco.h>
#include "mjpc/task.h"
#include "mjpc/utilities.h"

namespace mjpc {{
{namespace_start}std::string {class_name}::XmlPath() const {{
  return GetModelPath("{task_dir}/task.xml");
}}

std::string {class_name}::XmlPath2() const {{
  return GetModelPath("{task_dir}/task.xml");
}}

std::string {class_name}::Name() const {{ 
  return "{task_name}"; 
}}

// ------- Residuals for {task_name} task ------
//   TODO: Describe your residuals here
//   Residual (0): TODO - implement your first residual
//   Residual (1): TODO - implement your second residual
//   Residual (2): control cost
// ------------------------------------------
void {class_name}::ResidualFn::Residual(const mjModel* model, const mjData* data,
                        double* residual) const {{
  // ---------- Residual 0 ----------
  // TODO: Implement your first residual
  residual[0] = 0.0;

  // ---------- Residual 1 ----------
  // TODO: Implement your second residual
  residual[1] = 0.0;

  // ---------- Control Cost ----------
  residual[2] = 0.0;
  for (int i = 0; i < model->nu; i++) {{
    residual[2] += data->ctrl[i] * data->ctrl[i];
  }}
}}
{namespace_end}
}}  // namespace mjpc
'''

TASK_XML_TEMPLATE = '''<mujoco model="{task_name}">
  <include file="../common.xml"/>
  <include file="{model_filename}" />

  <size nconmax="500" njmax="2000"/>

  <custom>
    <!-- agent settings -->
    <numeric name="agent_planner" data="1" />
    <numeric name="agent_horizon" data="1.0" />
    <numeric name="agent_timestep" data="0.01" />
    
    <!-- sampling planner -->
    <numeric name="sampling_sample_width" data="0.01" />
    <numeric name="sampling_control_width" data="0.015" />
    <numeric name="sampling_spline_points" data="10" />
    <numeric name="sampling_exploration" data="0.5" />
    
    <!-- gradient planner -->
    <numeric name="gradient_spline_points" data="10" />
    
    <!-- residual parameters (example) -->
    <numeric name="residual_parameter1" data="0.0 -1.0 1.0" />

    <!-- estimator settings -->
    <numeric name="estimator" data="0" />
  </custom>

  <sensor>
    <!-- cost sensors -->
    <user name="Residual0" dim="1" user="6 10.0 0 100.0 0.01"/>
    <user name="Residual1" dim="1" user="6 10.0 0 100.0 0.01"/>
    <user name="Control" dim="1" user="0 0.1 0.0 1.0"/>

    <!-- TODO: Add additional sensors for your task -->
  </sensor>
</mujoco>
'''

MODEL_XML_TEMPLATE = '''<mujoco model="{task_name} Model">
  <worldbody>
    <light name="top" pos="0 0 2"/>
    <geom name="floor" type="plane" size="2 2 0.1" rgba="0.8 0.8 0.8 1"/>
    
    <!-- TODO: Add your robot/model here -->
    <body name="body1" pos="0 0 0.5">
      <joint name="joint1" type="free"/>
      <geom name="geom1" type="box" size="0.1 0.1 0.1" rgba="0.8 0.2 0.2 1"/>
    </body>
  </worldbody>

  <actuator>
    <!-- TODO: Add your actuators here -->
  </actuator>
</mujoco>
'''


def create_task_files(task_name, namespace, task_dir, base_path):
    """Create all necessary files for a new task."""
    from datetime import datetime
    year = datetime.now().year
    
    # Prepare paths
    task_path = os.path.join(base_path, "mjpc", "tasks", task_dir)
    os.makedirs(task_path, exist_ok=True)
    
    # Prepare string replacements
    filename = task_dir.replace('_', '')
    class_name = task_name
    dir_upper = task_dir.upper().replace('/', '_')
    file_upper = filename.upper()
    
    # Namespace handling
    namespace_start = ""
    namespace_end = ""
    if namespace:
        namespace_start = f"namespace {namespace} {{\n"
        namespace_end = f"}}  // namespace {namespace}\n"
    
    # Create header file
    header_content = HEADER_TEMPLATE.format(
        year=year,
        DIR_UPPER=dir_upper,
        FILE_UPPER=file_upper,
        class_name=class_name,
        task_name=task_name,
        num_residuals=3,
        namespace_start=namespace_start,
        namespace_end=namespace_end
    )
    
    header_file = os.path.join(task_path, f"{filename}.h")
    with open(header_file, 'w') as f:
        f.write(header_content)
    print(f"✓ Created: {header_file}")
    
    # Create implementation file
    impl_content = IMPLEMENTATION_TEMPLATE.format(
        year=year,
        task_dir=task_dir,
        filename=filename,
        class_name=class_name,
        task_name=task_name,
        namespace_start=namespace_start,
        namespace_end=namespace_end
    )
    
    impl_file = os.path.join(task_path, f"{filename}.cc")
    with open(impl_file, 'w') as f:
        f.write(impl_content)
    print(f"✓ Created: {impl_file}")
    
    # Create task.xml
    model_filename = f"{task_dir}.xml"
    task_xml_content = TASK_XML_TEMPLATE.format(
        task_name=task_name,
        model_filename=model_filename
    )
    
    task_xml_file = os.path.join(task_path, "task.xml")
    with open(task_xml_file, 'w') as f:
        f.write(task_xml_content)
    print(f"✓ Created: {task_xml_file}")
    
    # Create model XML file
    model_xml_content = MODEL_XML_TEMPLATE.format(task_name=task_name)
    model_xml_file = os.path.join(task_path, model_filename)
    with open(model_xml_file, 'w') as f:
        f.write(model_xml_content)
    print(f"✓ Created: {model_xml_file}")
    
    return {
        'task_dir': task_dir,
        'filename': filename,
        'class_name': class_name,
        'namespace': namespace
    }


def update_cmake_lists(task_info, base_path):
    """Update CMakeLists.txt to include the new task source files."""
    cmake_file = os.path.join(base_path, "mjpc", "CMakeLists.txt")
    
    if not os.path.exists(cmake_file):
        print(f"✗ Error: {cmake_file} not found!")
        return False
    
    with open(cmake_file, 'r') as f:
        content = f.read()
    
    # Prepare source file lines
    cc_line = f'  tasks/{task_info["task_dir"]}/{task_info["filename"]}.cc'
    h_line = f'  tasks/{task_info["task_dir"]}/{task_info["filename"]}.h'
    
    # Check if already added
    if cc_line in content:
        print(f"⚠ Warning: Task already in CMakeLists.txt")
        return True
    
    # Find the last active task source and add after it
    lines = content.split('\n')
    new_lines = []
    last_task_idx = -1
    
    # First pass: find where to insert (after last active tasks/ line)
    for idx, line in enumerate(lines):
        if 'tasks/' in line and '.cc' in line and not line.strip().startswith('#'):
            last_task_idx = idx
    
    # Second pass: insert at appropriate location
    for idx, line in enumerate(lines):
        new_lines.append(line)
        
        # Add source files after last active task
        if idx == last_task_idx:
            new_lines.append(cc_line)
            new_lines.append(h_line)
    
    # Write back
    with open(cmake_file, 'w') as f:
        f.write('\n'.join(new_lines))
    
    print(f"✓ Updated: {cmake_file}")
    print(f"  Added: {cc_line}")
    print(f"  Added: {h_line}")
    
    return True


def update_tasks_registry(task_info, base_path):
    """Update tasks.cc to register the new task."""
    tasks_file = os.path.join(base_path, "mjpc", "tasks", "tasks.cc")
    
    if not os.path.exists(tasks_file):
        print(f"✗ Error: {tasks_file} not found!")
        return False
    
    with open(tasks_file, 'r') as f:
        content = f.read()
    
    # Prepare include and instantiation
    include_line = f'#include "mjpc/tasks/{task_info["task_dir"]}/{task_info["filename"]}.h"'
    
    if task_info['namespace']:
        instantiation = f'std::make_shared<{task_info["namespace"]}::{task_info["class_name"]}>()'
    else:
        instantiation = f'std::make_shared<{task_info["class_name"]}>()'
    
    # Check if already added
    if include_line in content:
        print(f"⚠ Warning: Task already registered in {tasks_file}")
        return True
    
    # Find the last active include and add new include after it
    lines = content.split('\n')
    new_lines = []
    include_added = False
    instantiation_added = False
    last_include_idx = -1
    last_task_idx = -1
    
    # First pass: find where to insert
    for idx, line in enumerate(lines):
        if '#include "mjpc/tasks/' in line and not line.strip().startswith('//'):
            last_include_idx = idx
        if 'std::make_shared<' in line and not line.strip().startswith('//'):
            last_task_idx = idx
    
    # Second pass: insert at appropriate locations
    for idx, line in enumerate(lines):
        new_lines.append(line)
        
        # Add include after last active include
        if not include_added and idx == last_include_idx:
            new_lines.append(include_line)
            include_added = True
        
        # Add instantiation after last active task
        if not instantiation_added and idx == last_task_idx:
            indent = len(line) - len(line.lstrip())
            new_lines.append(' ' * indent + f'{instantiation},')
            instantiation_added = True
    
    # Write back
    with open(tasks_file, 'w') as f:
        f.write('\n'.join(new_lines))
    
    print(f"✓ Updated: {tasks_file}")
    print(f"  Added include: {include_line}")
    print(f"  Added instantiation: {instantiation}")
    
    return True


def main():
    parser = argparse.ArgumentParser(
        description='Create a new task for MuJoCo MPC',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog='''
Examples:
  # Simple task
  python create_task.py --name BoxPush --dir box_push
  
  # Task with namespace
  python create_task.py --name Tracking --namespace humanoid --dir humanoid/tracking
  
  # Custom base path
  python create_task.py --name MyTask --dir my_task --base /path/to/mujoco_mpc
        '''
    )
    
    parser.add_argument('--name', required=True, help='Task class name (e.g., BoxPush)')
    parser.add_argument('--namespace', default='', help='Optional namespace (e.g., humanoid)')
    parser.add_argument('--dir', required=True, help='Task directory name (e.g., box_push or humanoid/tracking)')
    parser.add_argument('--base', default='.', help='Base path to mujoco_mpc repository (default: current directory)')
    
    args = parser.parse_args()
    
    # Validate base path
    base_path = os.path.abspath(args.base)
    mjpc_path = os.path.join(base_path, 'mjpc')
    if not os.path.exists(mjpc_path):
        print(f"✗ Error: mjpc directory not found at {mjpc_path}")
        print(f"  Make sure you're running this from the mujoco_mpc root directory")
        print(f"  or specify the correct path with --base")
        sys.exit(1)
    
    print(f"\n{'='*60}")
    print(f"Creating new MuJoCo MPC task: {args.name}")
    print(f"{'='*60}\n")
    
    # Create task files
    task_info = create_task_files(args.name, args.namespace, args.dir, base_path)
    
    print()
    
    # Update CMakeLists.txt
    update_cmake_lists(task_info, base_path)
    
    print()
    
    # Update tasks registry
    update_tasks_registry(task_info, base_path)
    
    print(f"\n{'='*60}")
    print("✓ Task creation complete!")
    print(f"{'='*60}\n")
    
    print("✅ Task is fully configured and will appear in the Model dropdown!")
    print("\nNext steps:")
    print("1. Implement the residual function in the .cc file")
    print("2. Update the XML files with your robot model and sensors")
    print("3. Rebuild the project:")
    print("   cd build && cmake .. && ninja")
    print()


if __name__ == '__main__':
    main()
