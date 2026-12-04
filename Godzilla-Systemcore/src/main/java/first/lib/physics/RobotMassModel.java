package first.lib.physics;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

import org.wpilib.math.geometry.Translation3d;

import first.lib.physics.joints.FixedJoint;
import first.lib.physics.joints.Joint;
import first.lib.physics.joints.JointState;

/**
 * The full robot as a tree of rigid bodies connected by joints. The root is the floating chassis; every other body
 * hangs off a parent through a {@link Joint}.
 *
 * <p>
 * The model is stateless: joint coordinates are supplied on each {@link #evaluate} call.
 *
 * <p>
 * Example usage:
 *
 * <pre>{@code
 * // Create the mass model with the chassis as its root
 * RigidBody chassis = RigidBody.fromCad(chassisMass, chassisCom,
 *     chassisIxx, chassisIyy, chassisIzz,
 *     chassisIxy, chassisIxz, chassisIyz);
 * RobotMassModel model = new RobotMassModel(chassis);
 *
 * // Add bodies and joints
 * RigidBody elevatorBody = RigidBody.fromCad(elevatorMass, elevatorCom,
 *     elevatorIxx, elevatorIyy, elevatorIzz,
 *     elevatorIxy, elevatorIxz, elevatorIyz);
 * RigidBody armBody = RigidBody.fromCad(armMass, armCom,
 *     armIxx, armIyy, armIzz,
 *     armIxy, armIxz, armIyz);
 *
 * // Add bodies (with their joints) to the mass model
 * // elevator attached to chassis
 * Node elevator = model.add(model.root(), new PrismaticJoint(elevatorMountInChassisFrame,
 *     elevatorMountInElevatorFrame, elevatorBody, 0, 1.2)); // elevator height goes from 0 to 1.2
 * // arm attached to elevator
 * Node arm = model.add(elevator, new RevoluteJoint(armMountInElevatorFrame,
 *     armMountInArmFrame, armBody)); // arm can rotate infinitely
 *
 * // pose, vel, ... is chassis pose, vel, ...,
 * // h, hd, hdd is elevator height, vel, accel,
 * // th, thd, thdd is arm angle, angular vel, angular accel
 * // calculate the current state of the mass model
 * Snapshot snap = model.evaluate(new RigidBodyState(chassis, pose, vel, accel, omega, alpha),
 *     Map.of(
 *         elevator, new JointState(h, hd, hdd),
 *         arm, new JointState(th, thd, thdd)));
 * Translation3d com = snap.comWorld();
 * }</pre>
 */
public class RobotMassModel {
  /** Handle to a body in the tree. Used to add children and to supply joint coordinates. */
  public static final class Node {
    private final RobotMassModel owner;
    private final int index; // position in the model's node list
    private final Node parent; // null for the chassis
    private final Joint joint; // joint connecting this node to its parent; null for the chassis
    private final RigidBody body;
    private final boolean requiresState;

    private Node(RobotMassModel owner, int index, Node parent, Joint joint, RigidBody body) {
      this.owner = owner;
      this.index = index;
      this.parent = parent;
      this.joint = joint;
      this.body = body;
      this.requiresState = !(joint instanceof FixedJoint);
    }

    /** This node's mass properties, in its own body frame. */
    public RigidBody body() {
      return body;
    }
  }

  private final List<Node> nodes = new ArrayList<>(); // parents always precede children
  private final Node root;

  /** A model holding only the chassis, the floating root. Add mechanisms with {@link #add}. */
  public RobotMassModel(RigidBody chassis) {
    this.root = new Node(this, 0, null, null, chassis);
    nodes.add(root);
  }

  /** The chassis node, the root of the tree. */
  public Node root() {
    return root;
  }

  /**
   * Attach {@code joint}'s child body to {@code parent}.
   *
   * @return the child's node, used to attach further bodies and to key its {@link JointState} in {@link #evaluate}
   * @throws IllegalArgumentException if {@code parent} belongs to a different model
   */
  public Node add(Node parent, Joint joint) {
    checkOwner(parent);
    Node n = new Node(this, nodes.size(), parent, joint, joint.childBody());
    nodes.add(n);
    return n;
  }

  private void checkOwner(Node n) {
    if (n.owner != this) {
      throw new IllegalArgumentException("node belongs to a different model");
    }
  }

  /**
   * Compute every body's absolute state in one forward pass (parents precede children).
   *
   * @param chassisState the chassis's absolute state: world-frame kinematics of the chassis body-frame origin
   * @param coords joint states keyed by the child node of each non-fixed joint, exactly one per such node
   * @throws IllegalArgumentException if a non-fixed joint's state is missing, a state is given for a fixed joint or a
   *         node of another model, or a joint coordinate is outside its limits
   */
  public Snapshot evaluate(RigidBodyState chassisState, Map<Node, JointState> coords) {
    RigidBodyState[] states = new RigidBodyState[nodes.size()];
    states[0] = chassisState;
    int used = 0;
    for (int i = 1; i < nodes.size(); i++) {
      Node n = nodes.get(i);
      JointState js = JointState.ZERO;
      if (n.requiresState) {
        js = coords.get(n);
        if (js == null) {
          throw new IllegalArgumentException("missing joint state for node " + n.index);
        }
        used++;
      }
      states[i] = n.joint.childState(states[n.parent.index], js);
    }
    if (used != coords.size()) {
      checkNoExtraStates(coords);
    }
    return new Snapshot(states);
  }

  /** Slow path, only reached when the map has more entries than the model needs. */
  private void checkNoExtraStates(Map<Node, JointState> coords) {
    for (Node n : coords.keySet()) {
      checkOwner(n);
      if (!n.requiresState) {
        throw new IllegalArgumentException("joint state given for fixed-joint node " + n.index);
      }
    }
  }

  /** Immutable result of one evaluation: all body states plus whole-robot aggregates. */
  public final class Snapshot {
    private final RigidBodyState[] states;
    private final double totalMass;

    private Snapshot(RigidBodyState[] states) {
      this.states = states;
      double m = 0;
      for (RigidBodyState s : states) {
        m += s.body.massKg;
      }
      totalMass = m;
    }

    /** One body's absolute state in this snapshot. */
    public RigidBodyState stateOf(Node n) {
      checkOwner(n);
      return states[n.index];
    }

    /** Total robot mass, kg. */
    public double totalMassKg() {
      return totalMass;
    }

    /** Whole-robot center of mass, world frame. */
    public Translation3d comWorld() {
      Translation3d sum = Translation3d.ZERO;
      for (RigidBodyState s : states) {
        sum = sum.plus(s.comWorld().times(s.body.massKg));
      }
      return sum.times(1.0 / totalMass);
    }

    /** Whole-robot center-of-mass velocity, world frame. */
    public Translation3d comVelocity() {
      Translation3d sum = Translation3d.ZERO;
      for (RigidBodyState s : states) {
        sum = sum.plus(s.comVelocity().times(s.body.massKg));
      }
      return sum.times(1.0 / totalMass);
    }

    /** Whole-robot center-of-mass acceleration, world frame. */
    public Translation3d comAcceleration() {
      return netForce().times(1.0 / totalMass);
    }

    /** Sum of m * a_com over all bodies (gravity not included). */
    public Translation3d netForce() {
      Translation3d sum = Translation3d.ZERO;
      for (RigidBodyState s : states) {
        sum = sum.plus(s.netForce());
      }
      return sum;
    }

    /** Total force the floor must supply: sum of m(a - g). */
    public Translation3d supportForce() {
      Translation3d sum = Translation3d.ZERO;
      for (RigidBodyState s : states) {
        sum = sum.plus(s.supportForce());
      }
      return sum;
    }

    /** Total moment about world point {@code point} the floor must supply (gravity included). */
    public Translation3d supportMomentAbout(Translation3d point) {
      Translation3d sum = Translation3d.ZERO;
      for (RigidBodyState s : states) {
        sum = sum.plus(s.supportMomentAbout(point));
      }
      return sum;
    }

    /** Total net moment about {@code point} (gravity not included). */
    public Translation3d netMomentAbout(Translation3d point) {
      Translation3d sum = Translation3d.ZERO;
      for (RigidBodyState s : states) {
        sum = sum.plus(s.netMomentAbout(point));
      }
      return sum;
    }
  }
}
