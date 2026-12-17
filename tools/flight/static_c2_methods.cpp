void FastExplorationFSM::taskStaticExecutionFeedback(int active,bool done,int candidate,bool rejected,
                                                   double now,double observation_s){
  if(!task_static_c2_.enabled&&expl_manager_->task_static_events_.review_budget.policy!="legacy"){
    if(task_static_work_&&task_static_gate_.published&&active==task_static_gate_.proposal&&
       executed_data_&&executed_id_==active&&!(candidate==active&&rejected)){
      task_stopped_review_=*task_static_work_;
      // Solver ownership ends on acceptance. Pin the executing component
      // until the stopped observation ends, even across a camera gap.
      expl_manager_->task_static_events_.setExecutingSources(task_stopped_review_->members);
      task_stopped_proposal_=active;
      task_observe_since_=-1.;
      ROS_INFO("STATIC_REVIEW activated token=%llu proposal=%d gain=%.6f sim=%.6f",
               static_cast<unsigned long long>(task_stopped_review_->token),active,task_stopped_review_->gain,now);
    }
    if(task_stopped_review_&&active==task_stopped_proposal_&&done&&task_observe_since_<0.){
      task_observe_since_=now;
      ROS_INFO("STATIC_REVIEW arrived proposal=%d sim=%.6f",active,now);
    }
  }
  if(task_static_c2_.enabled){
    // This runs after the existing callback has applied matching active feedback.
    // Publishing or authorization-pending feedback cannot release a solver slot.
    task_static_monitor_.feedback(active,done,now,observation_s);
    if(task_static_work_&&task_static_gate_.published&&executed_data_&&
       task_static_monitor_.accept(*task_static_work_,task_static_cancel_,active,executed_id_,
          candidate==task_static_gate_.proposal&&rejected)){
      expl_manager_->task_static_events_.finish(task_static_work_->token);
      task_static_work_.reset();expl_manager_->task_static_evaluation_.reset();
      task_static_prior_goal_valid_=false;task_static_cancel_.reset();
      task_static_gate_.resetProposal();task_static_c2_.reset();
      task_static_monitor_.feedback(active,done,now,observation_s);
    }
    expl_manager_->task_static_events_.setExecutingSources(task_static_monitor_.reservedSources());
  }
}
