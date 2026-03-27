package org.firstinspires.ftc.teamcode.mechanisms;

import java.util.ArrayList;
import java.util.Arrays;

public class Fred {

    public interface Task {
        /**
         * Called once per loop.
         * @return false when the task has completed.
         */
        boolean run();
    }

    public interface TaskNonLooping {
        void run();
    }

    /**
     *
     * used to create a task inline without needing to define it previously
     *<p>to use inline, use a lambda: new InstantTask(() -> {put code here});
     *
     */
    public static class InstantTask implements Task {

        TaskNonLooping task;

        public InstantTask(TaskNonLooping task) {
            this.task = task;
        }

        public boolean run() {
            task.run();
            return false;
        }

    }

    public static class SequentialTask implements Task {
        ArrayList<Task> tasks;
        int currentTask;

        public SequentialTask(Task... tasks) {
            this.tasks = new ArrayList<>(Arrays.asList(tasks));
            currentTask = 0;
        }

        public boolean run() {
            if (!tasks.get(currentTask).run()) {
                currentTask++;
            }

            return (currentTask < tasks.size());
        }
    }

    private ArrayList<Task> tasks = new ArrayList<>();

    /**
     *
     * Runs the tasks in queue either sequentially or in parallel.
     *
     * @param updateSequentially    runs sequentially if true, and runs in parallel if false
     *
     */
    public void update(boolean updateSequentially) {
        if (tasks.isEmpty()) return;
        if (updateSequentially) {
            if (!tasks.get(0).run()) {
                tasks.remove(0);
            }
        } else {
            update();
        }
    }
    /**
     *
     * Runs the tasks in queue in parallel.
     *
     *
     */
    public void update() {
        if (tasks.isEmpty()) return;
        ArrayList<Task> newTasks = new ArrayList<>();
        for (Task task : tasks) {
            if (task.run()) {
                newTasks.add(task);
            }

        }
        tasks = newTasks;
    }


    public void addTask(Task task) {
        tasks.add(task);
    }

    public void clear() {
        tasks.clear();
    }
}

