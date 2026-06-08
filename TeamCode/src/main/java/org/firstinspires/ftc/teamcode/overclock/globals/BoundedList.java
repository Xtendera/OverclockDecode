package org.firstinspires.ftc.teamcode.overclock.globals;

import androidx.annotation.NonNull;

import java.util.LinkedList;

public class BoundedList<T> {
    private final LinkedList<T> list = new LinkedList<>();
    private final int maxSize;

    public BoundedList(int maxSize) {
        this.maxSize = maxSize;
    }

    public void push(T item) {
        if (list.size() >= maxSize) {
            list.removeFirst(); // Remove oldest
        }
        list.addLast(item); // Add newest
    }

    public LinkedList<T> getList() {
        return new LinkedList<>(list); // Return a copy
    }

    public int size() {
        return list.size();
    }

    @NonNull
    @Override
    public String toString() {
        return list.toString();
    }
}
