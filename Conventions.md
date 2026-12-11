# Raid One Conventions.
You **must** use these conventions.

## Branch Conventions  
1) **1 branch, 1 feature.** Only work on one thing for every branch.
  
2) **Commit and PUSH.** This will make sure you don't suddenly dump 5000 errors on code by not pushing it so that others can use it.

     2a) When do you commit? When you make a small change. Any small change.

     2b) When do you push?
         1. When you are ready to give code for other people to use or look at.
         2. When you finish a session, leave a location, or take a large break.
      
3) **Branch Naming:** After you branch off of another branch, use [original branch name.new feature] as your branch name - this helps with clarity of what code is already included.
   
     3a) Put branch names in lowercase, singular form. (E.g use skeleton.arm instead of sKeletonS.ARms).

     3b) Use dashes between multiple words in a branch.
   
4) **Don't leave random branches**: Either kill or merge the branch when you stop working on it. Stop leaving random branches behind.

5) **Commit names should be short, capitalized, and in imperative case** E.g: `Fix arm PID` or `Create intake subsystem`)
   
6) **Commits should contain one edit, not 10 edits.** One edit does not mean one file, but one feature that was changed/fixed/added) A.K.A. SMALL COMMITS
7) **Commit names should be short, capitalized, and in imperative case** E.g: `Fix arm PID` or `Create intake subsystem`
   
8) **Commits should contain one edit, not 10 edits.** One edit does not mean one file, but one feature that was changed/fixed/added



   
## Code Conventions
1) **Comment, comment, comment**: We are not raid zero, and have a much wider range of experience. Do not leave your spaghetti code uncommented for the poor freshmen to debug later.

   1a) Use Javadoc to comment, putting comments right above the method so when you hover over a method,  it's easy to see a description. Use @param and @return to also describe what parameters and what the method returns

2) **Use obvious names for methods**: Anyone should be able to read the code easily. Use get and set for getter and setter methods, and all other methods should have concise names.

3) **Naming Classes**: Use lowercase camel case (e.g exampleObject) for instances of the class (objects), but uppercase camel case for the class itself to minimize confusion (e.g ExampleClass).

4) **Commands**: Only put multi-system commands in the Commands folder, otherwise use method chaining inside the subsystem to create commands. Use camel case for commands.

5) **Use Ctrl+Shift+F**: Please auto-format the code so it is just a *little* bit less displeasing to the eye.

6) **Constants**: Constants should go in the constants file. Each constant should be in a class inside the constants class, with the same name as the subsystem. Further class divisions are not necessary but may help organization. Constants must be in ALL CAPS.

7) **Units**: Units should ALL be in CAPS, in METIRC and USEFUL units, you should place the unit names where you can (targetCM), so that the javadocs need not be constantly referenced. (E.g. CM, DEG, IN; not: cm, degrees)

## Code Structure
EXAMPLE:

robot/

├── subsystem/

│            ├── AlgaeIntake.java

│            └── AlgaeIntakeIO.java

│            └── Conversions.java

├── commands/

│            └── TierThreeAlgaeScore.java  <!-- (please do not use this name I cannot think of anything) -->

└── wrappers/

lib/


1) **Each subsystem should have its own folder inside the subsystem folder**: This is so we don't have to scroll past 5,294,245 files to get to where we want.

2) **Commands**

   2a) *Single Subsystem Commands*: These should be inside the regular subsystem file, you will chain commands, one way to do this is using lambda functions as detailed below.
   
        public Command algaeIntakeOut(){
            return Commands.run(() -> intake.releaseAlgae())
                .until(() -> !getAlgaeIntakeStatus())
                .andThen(() -> Timer.delay(Constants.AlgaeIntake.ALGAE_RELEASE_TIME))
                .andThen(() -> intake.stop());
        }
   
   2b) *Multi Subsystem Commands*: These should be in the Commands folder and each in its own file. Robot Container instantiates the commands, NOT the file itself.

3) **Lib Folder**: This is where the files that can be used across multiple years are used. Often these are mathematical calculations to make your life easier. Put this is raidone NOT in robot. If you can use it for next year's game, put it in lib.

4) **IO Files**: Stands for input-output and is where all the methods directly called from the hardware api's go. Put **anything that uses a vendor dep** in an IO file, and have getters and setter methods. Then, call the IO file methods in the actual ```subsystem.java``` file. 

   4a) **Examples:** Let's say you have an elevator that uses 2 kraken motors. Put all of the kraken config and actual movement functions inside the ``` elevatorIO.java ``` file. Only high-level methods should be put inside ```elevator.java```. Methods like ``` moveUp(double degrees); ``` inside ```elevator.java``` would call other methods like `spinMotorFor(double degrees)` inside the ```elevatorIO.java``` file. This makes it so that if any motor is changed, only the `elevatorIO.java` file has to be changed when we update.
   
   4b) Name the IO files subsystemnIO.java

   4c) Anything that relates directly to APIS is done in this file.

5) **Wrappers Folder**: Do not touch. That's it.
   
