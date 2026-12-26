# Create Task Script Documentation

## Overview

`create_task.py` is an automated task creation tool for MuJoCo MPC that generates all necessary files for a new task with proper structure and configuration.

## Location

```
mujoco_mpcBox/create_task.py
```

## Usage

```bash
python create_task.py --name TASK_NAME --dir DIRECTORY [OPTIONS]
```

## Arguments

| Argument | Required | Description | Example |
|----------|----------|-------------|---------|
| `--name` | Yes | Task class name (PascalCase) | `BoxPush`, `MyRobot` |
| `--dir` | Yes | Task directory name (snake_case) | `box_push`, `my_robot` |
| `--namespace` | No | Optional C++ namespace | `humanoid`, `manipulation` |
| `--base` | No | Base path to repository | `.` (default: current directory) |

## Examples

### Simple Task

```bash
python create_task.py --name BoxPush --dir box_push
```

Creates:
- `mjpc/tasks/box_push/boxpush.h`
- `mjpc/tasks/box_push/boxpush.cc`
- `mjpc/tasks/box_push/task.xml`
- `mjpc/tasks/box_push/box_push.xml`

### Task with Namespace

```bash
python create_task.py --name CustomBike --namespace humanoid --dir humanoid/custom_bike
```

Creates a task in `mjpc/tasks/humanoid/custom_bike/` with the
`humanoid::CustomBike` namespace.

### Task with Custom Base Path

```bash
python create_task.py --name MyTask --dir my_task --base /path/to/mujoco_mpc
```

## What Gets Created

### 1. Source Files

#### Header File (`taskname.h`)
- Task class declaration
- Inherits from `Task`
- Includes `XmlPath()`, `XmlPath2()`, and `Name()` methods
- ResidualFn inner class for cost computation
- Proper copyright headers and include guards

#### Implementation File (`taskname.cc`)
- Task class implementation
- XML path configuration
- Residual function template with:
  - Residual 0: Custom objective (template)
  - Residual 1: Custom objective (template)
  - Residual 2: Control cost

### 2. XML Files

#### Task Configuration (`task.xml`)
```xml
<mujoco model="TaskName">
  <include file="../common.xml"/>
  <include file="model.xml"/>
  
  <size nconmax="500" njmax="2000"/>
  
  <custom>
    <!-- Agent settings -->
    <numeric name="agent_planner" data="1"/>
    <numeric name="agent_horizon" data="1.0"/>
    <numeric name="agent_timestep" data="0.01"/>
    
    <!-- Planner settings -->
    <numeric name="sampling_spline_points" data="10"/>
    <numeric name="gradient_spline_points" data="10"/>
    
    <!-- Residual parameters -->
    <numeric name="residual_parameter1" data="0.0 -1.0 1.0"/>
  </custom>
  
  <sensor>
    <!-- Cost sensors -->
    <user name="Residual0" dim="1" user="6 10.0 0 100.0 0.01"/>
    <user name="Residual1" dim="1" user="6 10.0 0 100.0 0.01"/>
    <user name="Control" dim="1" user="0 0.1 0.0 1.0"/>
  </sensor>
</mujoco>
```

#### Model File (`model.xml`)
- Basic robot model template
- Floor, lighting, simple body
- Placeholder for your robot definition

### 3. Build System Registration

The script automatically adds (commented out) to:

#### `mjpc/CMakeLists.txt`
```cmake
# tasks/your_task/yourtask.cc
# tasks/your_task/yourtask.h
```

#### `mjpc/tasks/tasks.cc`
```cpp
// #include "mjpc/tasks/your_task/yourtask.h"

// std::make_shared<YourTask>()
```

## Output Example

```
============================================================
Creating new MuJoCo MPC task: BoxPush
============================================================

✓ Created: mjpc/tasks/box_push/boxpush.h
✓ Created: mjpc/tasks/box_push/boxpush.cc
✓ Created: mjpc/tasks/box_push/task.xml
✓ Created: mjpc/tasks/box_push/box_push.xml

✓ Updated: mjpc/CMakeLists.txt
  Added (commented): # tasks/box_push/boxpush.cc
  Added (commented): # tasks/box_push/boxpush.h

✓ Updated: mjpc/tasks/tasks.cc
  Added (commented): // #include "mjpc/tasks/box_push/boxpush.h"
  Added (commented): // std::make_shared<BoxPush>()

============================================================
✓ Task creation complete!
============================================================
```

## Next Steps After Creation

1. **Implement Residual Function**
   ```cpp
   void Residual(const mjModel* model, const mjData* data,
                 double* residual) const {
     // Your cost computation here
     residual[0] = /* position error */;
     residual[1] = /* velocity error */;
     residual[2] = /* control cost */;
   }
   ```

2. **Update XML Files**
   - Define your robot model in `model.xml`
   - Configure sensors in `task.xml`
   - Adjust cost weights and parameters

3. **Enable the Task**
   ```bash
   python toggle_task.py --dir your_task --enable
   ```

4. **Rebuild**
   ```bash
   cd build
   cmake ..
   ninja
   ```

5. **Task appears in Model dropdown!**

## Features

- ✅ Complete C++ source generation with modern standards
- ✅ Proper XML configuration with memory/contact limits
- ✅ Automatic build system integration
- ✅ Template residual function
- ✅ Namespace support for organized tasks
- ✅ Created as commented out (safe by default)
- ✅ Includes `XmlPath2()` method (required by framework)

## File Structure Created

```
mjpc/tasks/your_task/
├── yourtask.h          # Header file
├── yourtask.cc         # Implementation
├── task.xml            # MPC configuration
└── your_task.xml       # Robot model
```

## Common Issues

### Task Name vs Directory Name
- **Name**: PascalCase, used for C++ class (`BoxPush`)
- **Directory**: snake_case, used for file paths (`box_push`)
- **Filename**: lowercase no separator (`boxpush.cc`)

### Already Exists Warning
If you see "Task already in CMakeLists.txt" or "Task already registered", the task was previously created. Use `delete_task.py` first to remove it.

### Namespace Considerations
When using namespaces:
- Directory should reflect namespace: `humanoid/walk`
- Class becomes: `humanoid::Walk`
- Include becomes: `mjpc/tasks/humanoid/custom_bike/custombike.h`

## Related Tools

- **[toggle_task.py](TOGGLE_TASK.md)** - Enable/disable tasks
- **delete_task.py** - Remove tasks
- **[TASK_CREATION_GUIDE.md](../TASK_CREATION_GUIDE.md)** - Detailed task development guide

## Tips

1. **Start Simple**: Create basic task first, test, then add complexity
2. **Use Descriptive Names**: Make task names clear and specific
3. **Test Incrementally**: Build and test after each major change
4. **Reference Examples**: Look at existing tasks in `mjpc/tasks/` for patterns
5. **Keep XMLs Small**: Start with minimal models, add details later

## Support

For more information:
- MuJoCo MPC Documentation: `docs/OVERVIEW.md`
- Task Creation Guide: `TASK_CREATION_GUIDE.md`
- GitHub Issues: https://github.com/google-deepmind/mujoco_mpc/issues
