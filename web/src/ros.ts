import * as ROSLIB from "roslib";

export interface ActionGoalHandle {
  cancel(): void;
}

export class RosClient {
  #ros: ROSLIB.Ros;
  #topics = new Map<string, ROSLIB.Topic>();
  #latest = new Map<string, unknown>();
  #services = new Map<string, ROSLIB.Service>();
  #actions = new Map<string, ROSLIB.Action>();

  constructor(url: string) {
    this.#ros = new ROSLIB.Ros({ url });
  }

  watch<T>(topic: string, messageType: string, onMsg?: (msg: T) => void): void {
    const t = new ROSLIB.Topic({ ros: this.#ros, name: topic, messageType });
    t.subscribe((msg) => {
      this.#latest.set(topic, msg);
      onMsg?.(msg as T);
    });
    this.#topics.set(topic, t);
  }

  unwatch(topic: string): void {
    this.#topics.get(topic)?.unsubscribe();
    this.#topics.delete(topic);
  }

  latest<T>(topic: string): T | undefined {
    if (!this.#topics.has(topic))
      console.warn(`latest(): '${topic}' was never watched`);
    return this.#latest.get(topic) as T | undefined;
  }

  #getTopic(name: string, messageType: string): ROSLIB.Topic {
    let t = this.#topics.get(name);

    if (!t) {
      t = new ROSLIB.Topic({ ros: this.#ros, name, messageType });
      this.#topics.set(name, t);
    }

    return t;
  }

  publish<T extends object>(topic: string, messageType: string, msg: T): void {
    this.#getTopic(topic, messageType).publish(msg);
  }

  #getService(name: string, serviceType: string): ROSLIB.Service {
    let s = this.#services.get(name);

    if (!s) {
      s = new ROSLIB.Service({ ros: this.#ros, name, serviceType });
      this.#services.set(name, s);
    }

    return s;
  }

  callService<Req extends object, Res = unknown>(
    name: string,
    serviceType: string,
    request: Req,
    timeoutMs = 5000,
  ): Promise<Res> {
    const service = this.#getService(name, serviceType);

    return new Promise<Res>((resolve, reject) => {
      const timer = setTimeout(
        () =>
          reject(
            new Error(`service '${name}' timed out after ${timeoutMs} ms`),
          ),
        timeoutMs,
      );

      service.callService(
        request,
        (res) => {
          clearTimeout(timer);
          resolve(res as Res);
        },
        (err) => {
          clearTimeout(timer);
          reject(new Error(`service '${name}' failed: ${err}`));
        },
      );
    });
  }

  #getAction(name: string, actionType: string): ROSLIB.Action {
    let a = this.#actions.get(name);

    if (!a) {
      a = new ROSLIB.Action({ ros: this.#ros, name, actionType });
      this.#actions.set(name, a);
    }

    return a;
  }

  // ROSLIB.Action (not the legacy, ROS1-actionlib-only ROSLIB.ActionClient)
  // speaks real ROS2 actions over rosbridge. onFeedback fires for every
  // feedback message; the returned promise resolves with the result on
  // success or rejects on failure/cancel. Call .cancel() on the returned
  // handle to cancel the goal.
  sendGoal<Goal extends object, Feedback = unknown, Result = unknown>(
    name: string,
    actionType: string,
    goal: Goal,
    onFeedback?: (feedback: Feedback) => void,
  ): { handle: ActionGoalHandle; result: Promise<Result> } {
    const action = this.#getAction(name, actionType);
    let goalId: string | undefined;

    const result = new Promise<Result>((resolve, reject) => {
      goalId = action.sendGoal(
        goal,
        (res) => resolve(res as Result),
        onFeedback as ((feedback: unknown) => void) | undefined,
        (err) => reject(new Error(`action '${name}' failed: ${err}`)),
      );
    });

    return {
      handle: {
        cancel: () => {
          if (goalId) action.cancelGoal(goalId);
        },
      },
      result,
    };
  }
}
