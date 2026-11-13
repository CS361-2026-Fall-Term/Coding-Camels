# Coding-Camels
This is the repository for the Coding Camels. We are all students in CS 361 during Fall Term 2026 at Oregon State University. We were tasked to create an autonomous search and rescue drone simulation that can handle user input (in the form of adjustments to the search).

## Product Goal
Our system shall provide a search and rescue simulation where a drone moves through the 3d environment searching for a missing person. The user of the system shall be able to provide input to the drone in order to aid in the search. The system will show the user information about the environment the drone is in during the run. Our program will end when the drone successfully finds the missing person. 

### Definition of Done
- All Acceptance Criteria have been satisfied
- The implementation is up to date with the main branch (at the time of a PR)
- Relevant tests (to ensure the feature works) have been enacted and passed
- The code is modular and has limited dependencies on other functions
- Relevant documentation has been updated in the form of a detailed PR and Teams message
- Evidence of successful completion is available in the PR/Teams message
- Functions/complicated code have comments to explain the code's function
- PR is approved by a Code Manager


## User Information
### Primary Users

 - Firefighters/Forest - Find lost/scared people or analyze damage caused by fires and other natural disasters
 - Police Department - Finding lost/scared /missing/wanted people
 - Military/Coast guard - Find a soldier that is lost and cut off from communications. OR find high-value enemy combatant or information about the environment.


Functional Requirements:
There shall be a missing person, drone, and drone operator
There shall be an environment that features terrain, obstacles, a missing person and a drone
The drone shall move autonomously based on choices and commands from the operator
The drone shall be able to detect once it can see the missing person and relay this information to the operator 
The operator shall receive information about the current state of the drone and the simulation beyond a simple visual.
The drone shall be able to navigate based on a search algorithm to locate the missing person
The drone shall be able to automatically avoid obstacles using LIDAR

Non-Functional Requirements:
The environment obstacles shall be clearly identified as their respective objects
The simulated drone shall clearly be identified as a drone to the operator.
The person shall be identifiable for the operator
The simulation shall run smoothly at minimum 30 frames per second under normal load
The operator shall be able to easily understand the interface and controls
The operator shall be able to configure several aspects of the simulation.

Product Goal:
Our system shall provide a search and rescue simulation where a drone moves through the 3d environment searching for a missing person. The user of the system shall be able to provide input to the drone in order to aid in the search. The system will show the user information about the environment the drone is in during the run. Our program will end when the drone successfully finds the missing person.

### User Scenario:

i. Scenario Overview

A person has been reported missing in Corvallis. A search-and-rescue operator, Hubert Humphrey, is responsible for organizing a drone search mission. Hubert uses a search and rescue program to enable autonomous drone search missions in a simulated environment representing Corvallis.

The objective of the software is to allow users to configure different test scenarios using random, real world mapping of Corvallis and allow users to adjust the missing person’s last-known location, age/mobility, and the time since they went missing. The simulation will also help users to test different types of search strategies and operator interventions.

ii. Creating and Configuring a Search Scenario
   
Hubert launches the program. He enters the last known position (LKP), time since they went missing, age, and mobility on the home menu. The operator chooses to activate the tutorial on the simulation’s launch. The program then loads the simulation of that location with a missing person hidden in the map and the drone placed at the missing person’s last known location.

iii. Following tutorials for user controls
   
Once the environment has loaded, the simulation pauses. Hubert is prompted with multiple pop-ups that describe the functionality of the simulation. Hubert learns the keybinds to manually control the drone, how he can interact with the mini-map to focus the auto-navigation, how to input a new LKP, and a description of the information displayed. Hubert reads this information and then closes the tutorial. The simulation begins.

iv. Identifying the Potential Search Area
   
Hubert can change the LKP of the missing person if there is additional information. If Hubert decides to do this, the drone will navigate to the new LKP and then recompute the probability map.

v. Obstacle Avoidance and Environment Features
   
When manually moving the drone, Hubert accidentally drives the drone into a tree and the drone stops just before it hits the tree. Hubert becomes confused and presses the button again to test the drone and it maintains its distance from the tree.

vi. Considering the Drone's Ability to Detect the Missing Person

Once the drone detects the missing person, the simulation ends and alerts Hubert, who closes the program.



---
## Dependencies
`python, numpy, panda3d`

## Installation Instructions
Use the following command to install Panda3D and then NumPy:

   ```bash
   pip install panda3d
   ```

   ```bash
   pip install numpy
   ```

Clone the repository:

   ```bash
   git clone (repository link)
   ```

Run main.py inside of the Panda3d-Coding-Camels directory.

### Note for Linux Users

Some Linux distributions require a virtual environment to install packages with `pip`.

Set up a virtual environment inside the cloned repository:

```bash
python -m venv .venv
```

This will create a virtual environment directory `.venv/`. 

Activate the environment:

```bash
source .venv/bin/activate
```

Now you can install Panda3D and NumPy to the environment:

```bash
pip install panda3d
```
```bash
pip install numpy
```

If the terminal session is ended while the environment is active, it must be reactivated before the program will run.
It can also be manually deactivated with

```
deactivate
```

---

## Team Information

### Team Members
  - Jackson Fischer (GitHub: @Fischeey)
  - Ella Burkle (GitHub: @burkleel)
  - Gabriel Alupoaei (GitHub: @CrabCakes12345)
  - Lauren Edwardsen (GitHub: @musiclover121)
  - Riku (Rick) Fukunaga (GitHub: @Ruler0682)
  - Andrew Fulton (GitHub: @fultonan)
  - Adam Awad (GitHub: @adamawaadd)

### Team Roles
  - **Backlog Coder:** Rick Fukunaga
  - **Project Support:** Andrew Fulton
  - **Code Managers:** Adam Awad & Gabriel Alupoaei
  - **Communications Manager:** Lauren Edwardsen
  - **Research Lead:** Jackson Fischer
  - **Team Leader:** Ella Burkle
