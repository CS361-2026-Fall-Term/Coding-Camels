# Coding-Camels
This is the repository for the Coding Camels. We are all students in CS 361 during Fall Term 2026 at Oregon State University. We were tasked to create an autonomous search and rescue drone simulation that can handle user input (in the form of adjustments to the search).

## Product Goal
Our system shall provide a search and rescue simulation where a drone moves through the 3d environment searching for a missing person. The user of the system shall be able to provide input to the drone in order to aid in the search. The system will show the user information about the environment the drone is in during the run. Our program will end when the drone successfully finds the missing person. 

### Definition of Done
 - All Acceptance Criteria have been satisfied
 - The implementation is up to date with the main branch (at the time of a PR)
 - Relevant tests (to ensure the feature works) have been enacted and passed
 - The code is modular and has limited dependencies on other functions
 - Relevant documentation has been updated in the form of a detailed PR and teams message
 - Evidence of successful completion is available in the PR/teams message
 - Functions/complicated code have comments to explain the code's function
 - Have a Code Manager look over the PR


## User Information
### Primary Users

 - Firefighters/Forest - Find lost/scared people or analyze damage caused by fires and other natural disasters
 - Police Department - Finding lost/scared /missing/wanted people
 - Military/Coast guard - Find a soldier that is lost and cut off from communications. OR find high-value enemy combatant or information about the environment.


### User Requirements

- The program shall successfully run from start to finish executing the primary functions. It must load the environment and objects, have the drone navigate to the desired location, have the drone execute a search pattern, and have the drone detect the missing person
- The program shall provide understandable and clear information to the user
- The program shall incorporate user controls to assist the drones navigation capabilities

### Functional Requirements

- There shall be an environment that features terrain, obstacles, a missing person and a drone
- The drone shall move autonomously based on choices and commands from the operator
- The drone shall be able to detect once it can see the missing person and relay this information to the operator
- The operator shall receive information about the current state of the drone and the simulation beyond a simple visual
- The drone shall be able to navigate based on a search algorithm to locate the missing person
- The drone shall be able to automatically avoid obstacles

### Non-Functional Requirements

- The environment obstacles shall be clearly identified as their respective objects
- The simulated drone shall clearly be identified as a drone to the operator
- The person shall be identifiable for the operator
- The simulation shall run smoothly at minimum 30 frames per second under normal load
- The operator shall be able to easily understand the interface and controls
- The operator shall be able to configure several aspects of the simulation

### User Scenario

**1. Scenario Overview**

A person has been reported missing in Corvallis. A search-and-rescue operator is responsible for organizing a drone search mission. The operator uses a Panda3D program that supports the simulation of autonomous drone search missions in an informed environment representing Corvallis.

The objective of the software is to allow users to configure different test scenarios (using real world representations of Corvallis) and provide human guidance to the drone. The simulation will also help users to test different types of search strategies and operator interventions.

**2. Creating and Configuring a Search Scenario**

Before starting a search mission, the operator will have the ability to control several aspects of the simulation such as choosing the search area via a selection of multiple maps, starting location, or drone attributes. These choices will be in a menu that will appear when the program runs, before the drone and environment are loaded.

**4. Multiple Detailed Realistic Environments**

The maps available to the user for selection should be detailed and realistic, featuring roads, buildings, and trees to make the simulation more realistic. These maps will be modified 3d models of real world terrain data captured from satellite imagery.

**5. Guidance tutorials for user controls**

Users will need guidance on how to operate the simulation to the desired effect, this will be accomplished through text guides on how to operate the drone and how to understand the simulation.

**6. User Controls**

As the search mission is active, the operator will need to be able to change the drones positioning and destination manually if desired. These controls need to be easy to understand and use for the user.

**7. Identifying the Potential Search Area**

While a search mission is active, the drone shall identify an area where the target might be with a high probability and will navigate to and search in it. It will also check to see if an area has already been searched. It will track the probability that a target is within a certain area.

**8. Obstacle Avoidance and Environment Features** 

When moving, the drone shall navigate an environment with many obstacles and avoid anything that could hit it, whether that may be an obstacle on the terrain or the terrain itself, as well as search for the target that could be hidden in some of the obstacles. 

**9. Considering the Drone's Ability to Detect the Missing Person** 

The search drone must have the capability to detect once it reaches the missing person it is searching for. This will be accomplished by detecting the object collision between the object standing in for the person and an invisible object beneath the drone.

**10. Search Algorithm** 

In order for the drone to locate the missing person it is required to automatically search an area based on a search algorithm that must be pre-programmed into the simulation so that the drone navigates in a way that is predictable and covers the entire search area.


---

## Installation Instructions
Use the following command to install Panda3D:

   ```bash
   pip install panda3d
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

Now you can install Panda3D to the environment:

```bash
pip install panda3d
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
