package org.firstinspires.ftc.teamcode.lib.CommandBase.PrebuiltActions;

import org.firstinspires.ftc.teamcode.lib.CommandBase.Action;

import java.util.function.Supplier;

public class ActionSwitchOnInit implements Action{
    Supplier<Integer> switchPosSupplier;
    Action[] actionList;
    Action activeAction;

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
        activeAction=actionList[switchPosSupplier.get()];
        activeAction.init();
    }

    @Override
    public void loop(){
        activeAction.init();
    }

    @Override
    public void shutdown() {
        activeAction.shutdown();
    }

    @Override
    public boolean finished() {
        return activeAction.finished();
    }
}
