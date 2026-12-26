# Toggle Task Script Documentation

## Overview

`toggle_task.py` is a utility for quickly enabling or disabling tasks in MuJoCo MPC by commenting/uncommenting their entries in the build system files.

## Location

```
mujoco_mpcBox/toggle_task.py
```

## Usage

```bash
python toggle_task.py --dir DIRECTORY [--enable | --disable]
```

## Arguments

| Argument | Required | Description |
|----------|----------|-------------|
| `--dir` | Yes | Task directory name to toggle (e.g., `box_push`, `humanoid/walk`) |
| `--enable` | No | Enable (uncomment) the task |
| `--disable` | No | Disable (comment out) the task |
| `--base` | No | Base path to repository (default: current directory) |

**Note**: If neither `--enable` nor `--disable` is specified, the script will **toggle** the task (flip its current state).

## Modes

### Toggle Mode (Default)

Automatically flips the task state:
- If task is **enabled** (uncommented) → **disable** it (comment it)
- If task is **disabled** (commented) → **enable** it (uncomment it)

```bash
python toggle_task.py --dir box_push
```

### Enable Mode

Explicitly enable a task (uncomment it):

```bash
python toggle_task.py --dir box_push --enable
```

### Disable Mode

Explicitly disable a task (comment it out):

```bash
python toggle_task.py --dir box_push --disable
```

## Examples

### Enable a Task

```bash
python toggle_task.py --dir box_push --enable
```

Output:
```
============================================================
Enabling MuJoCo MPC task: box_push
============================================================

CMakeLists.txt:
  ✓ Enabled: # tasks/box_push/boxpush.cc
  ✓ Enabled: # tasks/box_push/boxpush.h
✓ Updated CMakeLists.txt (2 changes)

tasks.cc:
  ✓ Enabled: // #include "mjpc/tasks/box_push/boxpush.h"
  ✓ Enabled: // std::make_shared<BoxPush>()
✓ Updated tasks.cc (2 changes)

============================================================
✓ Task toggle complete!
============================================================

Next steps:
1. Rebuild the project:
   cd build && cmake .. && ninja
2. Task will appear/disappear in Model dropdown
```

### Disable a Task

```bash
python toggle_task.py --dir box_push --disable
```

Changes:
- In `CMakeLists.txt`: `tasks/box_push/...` → `# tasks/box_push/...`
- In `tasks.cc`: `#include "mjpc/tasks/..."` → `// #include "mjpc/tasks/..."`
- In `tasks.cc`: `std::make_shared<BoxPush>()` → `// std::make_shared<BoxPush>()`

### Toggle Mode

```bash
python toggle_task.py --dir box_push
```

Automatically detects current state and flips it.

### Enable Multiple Tasks

```bash
python toggle_task.py --dir test_task --enable
python toggle_task.py --dir box_push --enable
python toggle_task.py --dir my_robot --enable
```

### Work from Different Directory

```bash
python toggle_task.py --dir box_push --enable --base /path/to/mujoco_mpc
```

## What Gets Modified

### 1. CMakeLists.txt (`mjpc/CMakeLists.txt`)

**Before (Disabled):**
```cmake
# tasks/box_push/boxpush.cc
# tasks/box_push/boxpush.h
tasks/humanoid/motion_tracking/motion_tracking.cc
```

**After Enable:**
```cmake
tasks/box_push/boxpush.cc
tasks/box_push/boxpush.h
tasks/humanoid/motion_tracking/motion_tracking.cc
```

### 2. tasks.cc (`mjpc/tasks/tasks.cc`)

**Before (Disabled):**
```cpp
// #include "mjpc/tasks/box_push/boxpush.h"
#include "mjpc/tasks/humanoid/motion_tracking/motion_tracking.h"

std::vector<std::shared_ptr<Task>> GetTasks() {
  return {
    // std::make_shared<BoxPush>(),
    std::make_shared<humanoid::HumanoidMotionTracking>(),
  };
}
```

**After Enable:**
```cpp
#include "mjpc/tasks/box_push/boxpush.h"
#include "mjpc/tasks/humanoid/motion_tracking/motion_tracking.h"

std::vector<std::shared_ptr<Task>> GetTasks() {
  return {
    std::make_shared<BoxPush>(),
    std::make_shared<humanoid::HumanoidMotionTracking>(),
  };
}
```

## Workflow Integration

### Complete Task Development Workflow

```bash
# 1. Create new task (commented out by default)
python create_task.py --name MyRobot --dir my_robot

# 2. Implement your task logic in .cc and .xml files
# ... edit files ...

# 3. Enable when ready to test
python toggle_task.py --dir my_robot --enable

# 4. Rebuild
cd build && cmake .. && ninja

# 5. Test in GUI - task appears in Model dropdown

# 6. If issues found, disable while fixing
python toggle_task.py --dir my_robot --disable

# 7. Re-enable after fixes
python toggle_task.py --dir my_robot --enable

# 8. When done, keep enabled or disable if not needed
```

### Managing Multiple Tasks

```bash
# Enable only the tasks you're actively working on
python toggle_task.py --dir task1 --enable
python toggle_task.py --dir task2 --enable
python toggle_task.py --dir task3 --disable
python toggle_task.py --dir task4 --disable

# Rebuild once
cd build && ninja

# Only task1 and task2 appear in GUI
```

## Features

- ✅ **Smart Toggle**: Automatically detects current state
- ✅ **Explicit Control**: Use `--enable` or `--disable` for clarity
- ✅ **Safe Operations**: Won't break if already in desired state
- ✅ **Dual Updates**: Modifies both CMakeLists.txt and tasks.cc
- ✅ **Clear Feedback**: Shows exactly what changed
- ✅ **Namespace Support**: Works with namespaced tasks
- ✅ **Partial Matching**: Handles commented and uncommented lines

## Related Tools

- **[create_task.py](CREATE_TASK.md)** - Create new tasks
- **delete_task.py** - Remove tasks completely
- **[TASK_CREATION_GUIDE.md](../TASK_CREATION_GUIDE.md)** - Task development guide

## Tips

1. **Always Rebuild**: After toggling, rebuild the project for changes to take effect
2. **Use Toggle for Quick Tests**: No need to remember current state
3. **Use Explicit Flags for Scripts**: In automated scripts, use `--enable`/`--disable` for clarity
4. **Check Git Status**: Review changes with `git diff` before committing
5. **Batch Operations**: Create shell scripts for common task combinations

## Support

For issues or questions:
- Check the examples in this documentation
- Review error messages carefully
- See related documentation: `docs/CONTRIBUTING.md`
- GitHub Issues: https://github.com/google-deepmind/mujoco_mpc/issues
