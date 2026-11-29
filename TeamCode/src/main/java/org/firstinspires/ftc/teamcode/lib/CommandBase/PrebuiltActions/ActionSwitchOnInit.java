package org.firstinspires.ftc.teamcode.lib.CommandBase.PrebuiltActions;

import org.firstinspires.ftc.teamcode.lib.CommandBase.Action;

import java.util.function.Supplier;

public class ActionSwitchOnInit implements Action{
    Supplier<Integer> switchPosSupplier;
    int switchPos;
    Action[] actionList;

    public ActionSwitchOnInit(Supplier<Integer> switchPosMethod, Action... actions){
        this.switchPosSupplier=switchPosMethod;
        this.actionList=actions;
    }

    public Action[] getActionList() {
        return actionList;
    }

    public void setActionList(Action... actions){
        actionList=actions;
    }

    @Override
    public void init(){
        switchPos=switchPosSupplier.get();
        actionList[switchPos].init();
    }

    @Override
    public void loop(){
        actionList[switchPos].init();
    }

    @Override
    public void shutdown() {
        actionList[switchPos].shutdown();
    }

    @Override
    public boolean finished() {
        return actionList[switchPos].finished();
    }
}
