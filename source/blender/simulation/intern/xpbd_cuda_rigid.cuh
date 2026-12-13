/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "xpbd_cuda_rigid.hh"
#include "xpbd_rigid_projection.hh"

namespace xpbd_gpu {

__device__ Vector operator+(Vector a, Vector b) { return {a.x+b.x,a.y+b.y,a.z+b.z}; }
__device__ Vector operator-(Vector a, Vector b) { return {a.x-b.x,a.y-b.y,a.z-b.z}; }
__device__ Vector operator-(Vector v) { return {-v.x,-v.y,-v.z}; }
__device__ Vector operator*(Vector a, Vector b) { return {a.x*b.x,a.y*b.y,a.z*b.z}; }
__device__ Vector operator*(Vector a, double s) { return {a.x*s,a.y*s,a.z*s}; }
__device__ Vector operator*(double s, Vector a) { return a*s; }
__device__ Vector operator/(Vector a, double s) { return {a.x/s,a.y/s,a.z/s}; }
__device__ void operator+=(Vector &a, Vector b) { a = a+b; }
__device__ double dot(Vector a, Vector b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
__device__ Vector cross(Vector a, Vector b)
{
  return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x};
}
__device__ double length(Vector v) { return sqrt(dot(v,v)); }

__device__ Rotation operator*(const Rotation &a, const Rotation &b)
{
  return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
          a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
          a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
          a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

__device__ Rotation conjugate(const Rotation &q)
{
  return {q.w, -q.x, -q.y, -q.z};
}

__device__ Rotation normalize(const Rotation &q)
{
  const double length = sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  if (!(length > 0.0)) {
    return {1, 0, 0, 0};
  }
  return {q.w / length, q.x / length, q.y / length, q.z / length};
}

__device__ Vector rotate(const Rotation &q, const Vector &v)
{
  const Vector axis(q.x, q.y, q.z);
  const Vector t = 2.0 * cross(axis, v);
  return v + q.w * t + cross(axis, t);
}

__device__ Vector rotation_vector(const Rotation &from, const Rotation &to)
{
  Rotation d = to * conjugate(from);
  if (d.w < 0.0) {
    d = {-d.w, -d.x, -d.y, -d.z};
  }
  const Vector axis(d.x, d.y, d.z);
  const double sine = length(axis);
  if (sine < 1e-12) {
    return 2.0 * axis;
  }
  return axis * (2.0 * atan2(sine, d.w) / sine);
}

__device__ Rotation turn(const Rotation &q, const Vector &v)
{
  const Rotation d = Rotation{0.0, v.x, v.y, v.z} * q;
  return normalize({q.w + 0.5 * d.w, q.x + 0.5 * d.x, q.y + 0.5 * d.y, q.z + 0.5 * d.z});
}

__device__ Rotation turn_exactly(const Rotation &q, const Vector &v)
{
  const double angle = length(v);
  if (angle < 1e-9) {
    return turn(q, v);
  }
  const Vector axis = v * (sin(0.5 * angle) / angle);
  return normalize(Rotation{cos(0.5 * angle), axis.x, axis.y, axis.z} * q);
}

__device__ Vector State::to_world(const Vector &local) const
{
  return this->position + rotate(this->rotation, local);
}

__device__ Vector State::apply_inverse_inertia(const Vector &v) const
{
  const Vector local = rotate(conjugate(this->rotation), v);
  return rotate(this->rotation, local * this->inverse_inertia);
}

__device__ double State::positional_weight(const Vector &arm, const Vector &normal) const
{
  if (!this->is_dynamic()) {
    return 0.0;
  }
  const Vector lever = cross(arm, normal);
  return this->inverse_mass + dot(lever, this->apply_inverse_inertia(lever));
}

__device__ double State::angular_weight(const Vector &axis) const
{
  if (!this->is_dynamic()) {
    return 0.0;
  }
  return dot(axis, this->apply_inverse_inertia(axis));
}

__device__ Vector to_local(const State &body, const Vector &world)
{
  return rotate(conjugate(body.rotation), world - body.position);
}

__device__ Vector previous_to_world(const State &body, const Vector &local)
{
  return body.previous_position + rotate(body.previous_rotation, local);
}

__device__ Vector axis_of(const Rotation &q, const int i)
{
  Vector axis{};
  axis[i] = 1.0;
  return rotate(q, axis);
}

/** Euler angles of a rotation that is X, then Y, then Z about the rotating axes. */
__device__ Vector to_euler(const Rotation &q)
{
  const double m00 = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  const double m01 = 2.0 * (q.x * q.y - q.w * q.z);
  const double m02 = 2.0 * (q.x * q.z + q.w * q.y);
  const double m12 = 2.0 * (q.y * q.z - q.w * q.x);
  const double m22 = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
  return Vector(atan2(-m12, m22), asin(fmin(1.0, fmax(-1.0, m02))), atan2(-m01, m00));
}

__device__ Rotation from_euler(const Vector &angles, const Rotation & /*frame*/)
{
  const Rotation x{cos(0.5 * angles.x), sin(0.5 * angles.x), 0.0, 0.0};
  const Rotation y{cos(0.5 * angles.y), 0.0, sin(0.5 * angles.y), 0.0};
  const Rotation z{cos(0.5 * angles.z), 0.0, 0.0, sin(0.5 * angles.z)};
  return x * y * z;
}

struct JointPose {
  Vector point_a, point_b;
  Rotation frame_a, frame_b;
};

__device__ void push(Body &body, const Vector &impulse, const Vector &arm)
{
  State &s = body.state;
  if (!s.is_dynamic()) {
    return;
  }
  s.position += impulse * s.inverse_mass * body.linear_factor;
  s.rotation = turn(s.rotation, s.apply_inverse_inertia(cross(arm, impulse)) * body.angular_factor);
}

/** Turn \a body by the angular positional \a impulse. */
__device__ void twist(Body &body, const Vector &impulse)
{
  State &s = body.state;
  if (!s.is_dynamic()) {
    return;
  }
  s.rotation = turn(s.rotation, s.apply_inverse_inertia(impulse) * body.angular_factor);
}

__device__ JointPose joint_pose(const Joint &j, const Body &a, const Body &b)
{
  return {a.state.to_world(j.point_a), b.state.to_world(j.point_b),
          a.state.rotation * j.frame_a, b.state.rotation * j.frame_b};
}

struct SurfaceContact : Contact {
  const Plane *planes;
};

__device__ double plane_distance(const Plane *planes, int count, Vector p, Vector hint,
                                 double tolerance, Vector &normal)
{
  double best = -1e300;
  if (count == 0) {
    normal = {0, 0, 1};
    return 1e300;
  }
  for (int i = 0; i < count; i++) {
    const double d = dot(p, planes[i].normal) - planes[i].offset;
    if (d > best) {
      normal = planes[i].normal;
      best = d;
    }
  }
  double chosen = best;
  if (best <= 0) {
    double facing = dot(normal, hint);
    for (int i = 0; i < count; i++) {
      const double d = dot(p, planes[i].normal) - planes[i].offset;
      const double f = dot(planes[i].normal, hint);
      if (d >= best - tolerance && f < facing - 1e-9) {
        chosen = d;
        facing = f;
        normal = planes[i].normal;
      }
    }
  }
  return chosen;
}

__device__ double outline(const SurfaceContact &c, Vector p, Vector hint, Vector &normal)
{
  if (c.shape == Hull) {
    return plane_distance(c.planes + c.first_plane, c.plane_count, p, hint, c.tolerance, normal);
  }
  if (c.shape == Cone || c.shape == Cylinder) {
    const double r = hypot(p.x, p.y);
    const double h = c.half_height, radius = c.shape_radius;
    const Vector radial = r > 1e-12 ? Vector{p.x/r, p.y/r, 0} : Vector{1, 0, 0};
    const bool cone = c.shape == Cone;
    const double scale = fmax(1e-300, hypot(2*h, radius));
    if (fabs(p.z) <= h && r <= (cone ? radius*(h-p.z)/fmax(2*h, 1e-300) : radius)) {
      if (cone) {
        const Vector slant = radial*(2*h/scale) + Vector{0, 0, radius/scale};
        const Plane faces[] = {{{0,0,-1}, h}, {slant, h*slant.z}};
        return plane_distance(faces, 2, p, hint, c.tolerance, normal);
      }
      const Plane faces[] = {{{0,0,1}, h}, {{0,0,-1}, h}, {radial, radius}};
      return plane_distance(faces, 3, p, hint, c.tolerance, normal);
    }
    const Vector q{r, p.z, 0};
    const Vector rim[] = {{0,h,0}, {radius,h,0}, {radius,-h,0}, {0,-h,0}};
    Vector delta{};
    double best = 1e300;
    for (int i = 0; i < 3; i += (cone && i == 0) ? 2 : 1) {
      const Vector edge = rim[cone && i == 0 ? 2 : i+1] - rim[i];
      const double t = dot(q-rim[i], edge)/fmax(dot(edge, edge), 1e-300);
      const Vector d = q - (rim[i] + edge*fmin(1.0, fmax(0.0, t)));
      if (dot(d,d) < best) {
        delta = d;
        best = dot(d,d);
      }
    }
    const double d = sqrt(best);
    normal = d > 1e-12 ? (radial*delta.x + Vector{0,0,delta.y})/d :
                         (cone && p.z >= 0 ? radial*(2*h/scale) + Vector{0,0,radius/scale} :
                                             Vector{0,0,p.z < 0 ? -1.0 : 1.0});
    return d;
  }
  if (c.shape != Box) {
    if (c.shape == Capsule) {
      p.z -= fmax(-c.half_height, fmin(c.half_height, p.z));
    }
    const double l = length(p);
    normal = l > 1e-12 ? p/l : (c.shape == Capsule ? Vector{1,0,0} : Vector{0,0,1});
    return l - c.shape_radius;
  }
  Vector q{}, outside{};
  int nearest = 0;
  for (int i = 0; i < 3; i++) {
    q[i] = fabs(p[i]) - c.half_extents[i];
    outside[i] = fmax(0.0, q[i]) * (p[i] < 0 ? -1 : 1);
    if (q[i] > q[nearest]) {
      nearest = i;
    }
  }
  const double distance = length(outside);
  if (distance > 0) {
    normal = outside/distance;
    return distance;
  }
  int chosen = nearest;
  double facing = p[nearest] < 0 ? -hint[nearest] : hint[nearest];
  for (int i = 0; i < 3; i++) {
    const double f = p[i] < 0 ? -hint[i] : hint[i];
    if (q[i] >= q[nearest] - c.tolerance && f < facing - 1e-9) {
      chosen = i;
      facing = f;
    }
  }
  normal = Vector{};
  normal[chosen] = p[chosen] < 0 ? -1 : 1;
  return q[chosen];
}

__device__ double contact_distance(const Body &b, Vector point, Vector hint,
                                   SurfaceContact &c, Vector &normal)
{
  const Vector p = to_local(b.state, point);
  if (c.thin_axis >= 0) {
    const double offset = p[c.thin_axis] - c.thin_center;
    if (c.side == 0) {
      c.side = offset >= 0 ? 1 : -1;
    }
    Vector projected = p;
    projected[c.thin_axis] = c.thin_center;
    if (outline(c, projected, Vector{}, normal) <= 1e-9) {
      normal = Vector{};
      normal[c.thin_axis] = c.side;
      return c.side*offset - c.thin_half - c.skin;
    }
  }
  return outline(c, p, hint, normal) - c.skin;
}

/* Solve the implicit midpoint angular momentum equation in principal axes. */
__device__ Vector spin(const State &s, Vector velocity, double dt)
{
  const Vector inv = s.inverse_inertia;
  if (inv.x <= 0 || inv.y <= 0 || inv.z <= 0) {
    return velocity;
  }
  const Vector inertia{1/inv.x, 1/inv.y, 1/inv.z};
  const Vector start = rotate(conjugate(s.rotation), velocity);
  Vector end = start;
  for (int i = 0; i < 8; i++) {
    const Vector mid = (start + end)*0.5;
    const Vector momentum = mid * inertia;
    const Vector residual = end*inertia - start*inertia + dt*cross(mid, momentum);
    Vector j[3];
    for (int k = 0; k < 3; k++) {
      Vector axis{};
      axis[k] = 1;
      j[k] = axis*inertia[k] + 0.5*dt*(cross(axis, momentum) + cross(mid, axis*inertia[k]));
    }
    const Vector cof = cross(j[1], j[2]);
    const double determinant = dot(j[0], cof);
    if (determinant == 0) {
      break;
    }
    const Vector step = Vector{dot(cof, residual), dot(cross(j[2], j[0]), residual),
                               dot(cross(j[0], j[1]), residual)} / determinant;
    end = end - step;
    if (length(step) <= 1e-12*(1 + length(end))) {
      break;
    }
  }
  return rotate(s.rotation, end);
}

extern "C" __global__ void xpbd_rigid_integrate(Body *bodies, int count, double dt)
{
  const int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= count || !bodies[i].state.is_dynamic()) {
    return;
  }
  Body &b = bodies[i];
  b.velocity = (b.velocity + b.acceleration*dt)*b.linear_decay*b.linear_factor;
  b.angular_velocity = b.angular_velocity*b.angular_decay*b.angular_factor;
  b.state.position += b.velocity*dt;
  b.angular_velocity += (spin(b.state, b.angular_velocity, dt) - b.angular_velocity)*b.angular_factor;
  b.state.rotation = turn_exactly(b.state.rotation, b.angular_velocity*dt);
}

/* Different islands are independent. Retain the host's ordered forward
 * and reverse Gauss-Seidel sweeps within each connected mechanism. */
extern "C" __global__ void xpbd_rigid_project(Body *bodies, Joint *joints, Contact *contacts,
                                               const Island *islands, const Plane *planes,
                                               int count, double dt,
                                               int joint_count, int contact_count)
{
  const int index = blockIdx.x * blockDim.x + threadIdx.x;
  if (index >= count) {
    return;
  }
  const Island island = islands[index];
  const auto solve_joint = [&](int i) {
    Joint &j = joints[i];
    blender::xpbd::rigid::projection::joint(j, bodies[j.a], bodies[j.b], dt);
  };
  const auto solve_contact = [&](int i) {
    SurfaceContact c;
    static_cast<Contact &>(c) = contacts[i];
    c.planes = planes;
    blender::xpbd::rigid::projection::contact(c, bodies[c.a], bodies[c.b]);
    contacts[i] = c;
  };
  for (int i = island.first_joint; i < island.end_joint; i++) {
    solve_joint(i);
  }
  for (int i = island.first_contact; i < island.end_contact; i++) {
    solve_contact(i);
  }
  if (contact_count > 1) {
    for (int i = island.end_contact; i-- > island.first_contact;) {
      solve_contact(i);
    }
  }
  if (joint_count > 1) {
    for (int i = island.end_joint; i-- > island.first_joint;) {
      solve_joint(i);
    }
  }
}

/* Factor the coupled head and angular spring rows in one block. The
 * diagonal and each row retain the CPU reduction order. */
extern "C" __global__ void xpbd_rigid_coupling(double *matrix, double *rhs, int n)
{
  const int lane = threadIdx.x;
  for (int j = 0; j < n; j++) {
    if (lane == 0) {
      double d = matrix[j*n+j];
      for (int k = 0; k < j; k++) {
        d -= matrix[j*n+k]*matrix[j*n+k];
      }
      matrix[j*n+j] = d > 0 ? sqrt(d) : 0;
    }
    __syncthreads();
    const double diagonal = matrix[j*n+j];
    if (diagonal == 0) {
      if (lane == 0) {
        rhs[0] = nan("");
      }
      return;
    }
    for (int i = j+1+lane; i < n; i += blockDim.x) {
      double sum = matrix[i*n+j];
      for (int k = 0; k < j; k++) {
        sum -= matrix[i*n+k]*matrix[j*n+k];
      }
      matrix[i*n+j] = sum/diagonal;
    }
    __syncthreads();
  }
  if (lane == 0) {
    for (int i = 0; i < n; i++) {
      double sum = rhs[i];
      for (int k = 0; k < i; k++) {
        sum -= matrix[i*n+k]*rhs[k];
      }
      rhs[i] = sum/matrix[i*n+i];
    }
    for (int i = n; i-- > 0;) {
      double sum = rhs[i];
      for (int k = i+1; k < n; k++) {
        sum -= matrix[k*n+i]*rhs[k];
      }
      rhs[i] = sum/matrix[i*n+i];
    }
  }
}

}  // namespace xpbd_gpu
