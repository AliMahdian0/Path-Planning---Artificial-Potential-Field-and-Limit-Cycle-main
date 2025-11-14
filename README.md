# Robot Path Planning: Artificial Repulsion (AR) vs Limit Cycle (LC)

A research project comparing two robot path planning algorithms with obstacle avoidance:
- **Artificial Repulsion (AR)**: Uses attractive and repulsive potential fields
- **Limit Cycle (LC)**: Uses limit cycle to navigate around obstacles

## 📋 Table of Contents

- [Introduction](#introduction)
- [Algorithms](#algorithms)
- [Project Structure](#project-structure)
- [Installation](#installation)
- [Usage](#usage)
- [Project Files](#project-files)
- [Results](#results)

## 🎯 Introduction

This project investigates and compares two different methods for robot path planning with obstacle avoidance. Both methods are designed to find the optimal path between start and goal points in the presence of a circular obstacle.

### Artificial Repulsion (AR)
This method uses a combination of attractive potential (to move towards the goal) and repulsive potential (to avoid the obstacle). The robot moves towards the goal using the combined gradient of these two potentials.

### Limit Cycle (LC)
This method uses the concept of limit cycles. The robot follows a circular path around the obstacle to pass it and reach the goal.

## 🔬 Algorithms

### AR Parameters
- **k_a**: Attractive coefficient
- **k_r**: Repulsive coefficient
- **safe_radius**: Safe distance radius from obstacle

### LC Parameters
- **alpha**: Parameter controlling the limit cycle shape
- **circle_radius**: Circular obstacle radius

## 📁 Project Structure

```
AR&LC_codes/
├── AR/                          # Artificial Repulsion algorithm files
│   ├── AR_alpha_range.py        # Test range of k_a and k_r parameters
│   ├── AR_main_plot.py          # Display path with specified parameters
│   ├── AR_min_alpha_different_center_obstacle.py
│   ├── AR_min_alpha_different_center_obstacle_plot.py
│   ├── AR_min_alpha_Up&Down_different_Obstacle.py
│   └── output_AR.txt            # Execution results
├── LC/                          # Limit Cycle algorithm files
│   ├── LC_alpha_range.py       # Test range of alpha values
│   ├── LC_first_distane_alpha_range.py
│   ├── LC_main_plot.py          # Display path with specified alpha
│   ├── LC_min_alpha_different_center_obstacle.py
│   ├── LC_min_alpha_different_center_obstacle_plot.py
│   ├── LC_min_alpha_Up&Down_different_obstacle.py
│   └── output_LC.txt            # Execution results
├── README.md                    # This file
├── LICENSE                      # MIT License
├── CONTRIBUTING.md              # Contributing guidelines
└── .gitignore                  # Files ignored by Git
```

## 🚀 Installation

### Prerequisites
- Python 3.7 or higher
- pip
- Git (for cloning the project)

### Installation

1. Clone the project:
```bash
git clone https://github.com/AliMahdian0/robot-path-planning-ar-lc.git
cd robot-path-planning-ar-lc
```

2. Install required packages:
```bash
pip install numpy matplotlib
```

### Setting up Git Repository (for GitHub publishing)

If you want to publish this project on GitHub:

```bash
# 1. Initialize git repository
git init

# 2. Add all files
git add .

# 3. Create initial commit
git commit -m "Initial commit: Robot path planning AR vs LC algorithms"

# 4. Add remote repository (replace REPO_NAME with your repository name)
git remote add origin https://github.com/AliMahdian0/REPO_NAME.git

# 5. Push to GitHub
git branch -M main
git push -u origin main
```

## 💻 Usage

### Running AR Algorithm

```bash
cd AR
python AR_main_plot.py
```

To find optimal parameters:
```bash
python AR_alpha_range.py
```

### Running LC Algorithm

```bash
cd LC
python LC_main_plot.py
```

To find optimal alpha parameter:
```bash
python LC_alpha_range.py
```

### Configuring Parameters

You can modify different parameters in the respective files:

**AR:**
```python
k_a = 0.000000001  # Attractive coefficient
k_r = 1.0          # Repulsive coefficient
x_start, y_start = 20, 20  # Start point
x_goal, y_goal = 90, 90    # Goal point
x_o, y_o = 30, 30          # Obstacle position
safe_radius = 10            # Safe radius
```

**LC:**
```python
alpha = 0.021              # Limit cycle parameter
circle_radius = 10          # Obstacle radius
target = (100, 100)        # Goal point
robot = (20, 20)           # Start point
```

## 📄 Project Files

### AR Files

| File | Description |
|------|-------------|
| `AR_alpha_range.py` | Search for optimal k_a and k_r parameter ranges |
| `AR_main_plot.py` | Display robot path with specified parameters |
| `AR_min_alpha_different_center_obstacle.py` | Find optimal parameters for different obstacle positions |
| `AR_min_alpha_different_center_obstacle_plot.py` | Plot 3D visualization of optimal parameters |
| `AR_min_alpha_Up&Down_different_Obstacle.py` | Test with obstacle at different upper and lower positions |

### LC Files

| File | Description |
|------|-------------|
| `LC_alpha_range.py` | Find optimal alpha value |
| `LC_first_distane_alpha_range.py` | Test alpha range for first distance |
| `LC_main_plot.py` | Display robot path with specified alpha |
| `LC_min_alpha_different_center_obstacle.py` | Find optimal alpha for different obstacle centers |
| `LC_min_alpha_different_center_obstacle_plot.py` | Plot optimal alpha vs obstacle center offset |
| `LC_min_alpha_Up&Down_different_obstacle.py` | Test with obstacle at different upper and lower positions |

## 📊 Results

Execution results of different files are stored in `output_AR.txt` and `output_LC.txt`.

### Example AR Results
- Finding shortest path by optimizing k_a and k_r
- Computing safest distance from obstacle

### Example LC Results
- Finding optimal alpha value to minimize traveled distance
- Analyzing algorithm behavior with obstacle position changes

## 🔧 Technologies

- **Python 3.7+**
- **NumPy**: Numerical computations
- **Matplotlib**: Plotting graphs and displaying paths

## 📝 Notes

- Robot path is simulated step by step
- Maximum 1000 steps considered to reach the goal
- Goal tolerance: 0.1 units
- Step size: 0.25 units

## 🤝 Contributing

To contribute to the project:
1. Fork this repository
2. Create a new branch (`git checkout -b feature/AmazingFeature`)
3. Commit your changes (`git commit -m 'Add some AmazingFeature'`)
4. Push to your branch (`git push origin feature/AmazingFeature`)
5. Open a Pull Request

## 📄 License

This project is licensed under the MIT License. See the `LICENSE` file for more details.

## 📸 Visualization

After running `*_main_plot.py` files, robot path plots are displayed including:
- Start position (green point)
- Goal position (red point)
- Obstacle position (blue point)
- Path traveled by the robot
- Safe circle around the obstacle

## ⚠️ Important Notes

- Before running optimization files (`*_alpha_range.py` and `*_min_alpha*`), note that these files may take a long time to execute
- To display plots, you need to use an environment that supports GUI
- In non-graphical environments, you can replace `plt.show()` with `plt.savefig('path.png')`

## 🔍 Example Output

### AR Algorithm
```
Final Distance to Obstacle: 10.000000
Total Distance Traveled: 98.765432
```

### LC Algorithm
```
Best alpha: 0.021000 with minimum distance: 112.436264
```

## 🐛 Bug Reports

If you encounter any issues, please create an [Issue](https://github.com/AliMahdian0/robot-path-planning-ar-lc/issues).

## 📚 References

- Artificial Potential Field method
- Limit Cycle navigation
- Robot path planning algorithms

## 📄 Citation

If you use this code in your research, please cite:

```
A. Mahdian, E. M. Miandoab, S. Mozaffari, and S. Alirezaee, "Limit Cycle-Based Obstacle Avoidance: 
A Comparative Study with Attractive-Repulsive Methods," 2025 International Symposium on Signals, 
Circuits and Systems (ISSCS), Iasi, Romania, 2025, pp. 1-6, doi: 10.1109/ISSCS66034.2025.11105597.
```

**Authors:**
- **Ali Mahdian** - Department of Engineering Science, University of Tehran, Tehran, Iran
- **Ehsan Maani Miandoab** - Department of Engineering Science, University of Tehran, Tehran, Iran
- **Saeed Mozaffari** - Department of Mechanical, Automotive and Materials Engineering, Windsor, Canada
- **Shahpour Alirezaee** - Department of Mechanical, Automotive and Materials Engineering, Windsor, Canada

**Paper Details:**
- **Conference:** 2025 International Symposium on Signals, Circuits and Systems (ISSCS)
- **Date:** 17-18 July 2025
- **Location:** Iasi, Romania
- **DOI:** 10.1109/ISSCS66034.2025.11105597

**Paper Link:** [IEEE Xplore](https://ieeexplore.ieee.org/abstract/document/11105597/authors#authors)

## 👤 Author

Ali Mahdian

- GitHub: [@AliMahdian0](https://github.com/AliMahdian0)

## 🙏 Acknowledgments

Thank you for using this project!

---

⭐ If you found this project useful, please give it a Star!

## 📝 Changelog

### [1.0.0] - 2024
- Initial implementation of AR algorithm
- Initial implementation of LC algorithm
- Added optimization files
- Added complete documentation
