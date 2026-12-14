// Accuracy / stability measurement for the bake.
//
// "Smoother" and "less jitter" are not the same thing as "more correct". This module measures the
// two ways the solve can actually be wrong, on the state that gets exported:
//   pen  - how deep two colliders overlap (mm)          -> penetration error
//   ang  - how far a joint's angle exceeds its limits   -> constraint error, degrees
//   lin  - how far a joint's position exceeds its limits -> constraint error, mm
//
// Everything is sampled once per frame right after the physics step, i.e. exactly the pose written
// to the .mbk. Off by default (--diag), so normal runs stay bit-identical and pay nothing.
#ifndef MMDB_DIAG_H_
#define MMDB_DIAG_H_

#include <btBulletDynamicsCommon.h>

#include <algorithm>
#include <cmath>
#include <vector>

namespace diag
{
    // MMD units -> mm (the add-on multiplies by 0.08 m afterwards, see .mbk docs).
    static const float kMmPerUnit = 80.0f;

    struct Frame
    {
        float pen = 0, ang = 0, lin = 0, jit = 0;
    };

    // Per-constraint ring of the last two relative rotation vectors (degrees), for the jitter term.
    struct JitState
    {
        btVector3 rv0, rv1;
        int have = 0;
    };
    inline std::vector<JitState>& Jit()
    {
        static std::vector<JitState> v;
        return v;
    }

    // Relative rotation of body B in body A's frame, as an axis*angle vector in degrees.
    inline btVector3 RelRotVec(const btTransform& ta, const btTransform& tb)
    {
        btQuaternion q = ta.getRotation().inverse() * tb.getRotation();
        const btScalar w = btFabs(q.getW());
        const btScalar s2 = btScalar(1) - w * w;
        if (s2 < btScalar(1e-12)) return btVector3(0, 0, 0);
        const btScalar s = btSqrt(s2);
        const btScalar ang = btScalar(2) * btAcos(w <= 1 ? w : btScalar(1));
        const btScalar k = ang * btScalar(57.29577951308232) / s;
        const btScalar sg = q.getW() >= 0 ? btScalar(1) : btScalar(-1);
        return btVector3(q.x(), q.y(), q.z()) * (k * sg);
    }

    inline std::vector<Frame>& Frames()
    {
        static std::vector<Frame> v;
        return v;
    }
    inline bool& On()
    {
        static bool b = false;
        return b;
    }

    inline void Sample(btDynamicsWorld* world)
    {
        if (!On() || !world) return;
        Frame f;

        // --- penetration: most negative contact distance over every manifold that the solver can act on ---
        // Only pairs with at least one *dynamic* body count. MMD models routinely ship hair/skirt
        // bodies sitting inside the body collider, and two kinematic (bone-driven) bodies generate
        // manifolds too - those overlaps are by design and never resolvable, so including them just
        // buries the number under a constant.
        btDispatcher* dp = world->getDispatcher();
        float worst = 0.0f;
        for (int i = 0; i < dp->getNumManifolds(); i++)
        {
            btPersistentManifold* m = dp->getManifoldByIndexInternal(i);
            const btCollisionObject* b0 = m->getBody0();
            const btCollisionObject* b1 = m->getBody1();
            if (!b0 || !b1) continue;
            if (b0->isStaticOrKinematicObject() && b1->isStaticOrKinematicObject()) continue;
            const int nc = m->getNumContacts();
            for (int j = 0; j < nc; j++)
            {
                const btScalar d = m->getContactPoint(j).getDistance();
                if (d < worst) worst = (float)d;
            }
        }
        f.pen = -worst * kMmPerUnit;

        // --- joint limits: D6 (and its spring subclass) expose the measured relative transform ---
        for (int i = 0; i < world->getNumConstraints(); i++)
        {
            btTypedConstraint* c = world->getConstraint(i);
            if (!c) continue;
            const int t = c->getConstraintType();
            if (t != D6_CONSTRAINT_TYPE && t != D6_SPRING_CONSTRAINT_TYPE &&
                t != D6_SPRING_2_CONSTRAINT_TYPE)
                continue;
            btGeneric6DofConstraint* d6 = static_cast<btGeneric6DofConstraint*>(c);
            d6->calculateTransforms();   // refreshes each motor's m_currentPosition / currentLinearDiff

            for (int a = 0; a < 3; a++)
            {
                btRotationalLimitMotor* m = d6->getRotationalLimitMotor(a);
                const btScalar cur = m->m_currentPosition;
                btScalar over = 0;
                if (m->m_loLimit <= m->m_hiLimit)
                {
                    if (cur < m->m_loLimit) over = m->m_loLimit - cur;
                    else if (cur > m->m_hiLimit) over = cur - m->m_hiLimit;
                }
                if (over > 0)
                    f.ang = std::max(f.ang, (float)(over * 57.29577951308232));
            }
            btTranslationalLimitMotor* lm = d6->getTranslationalLimitMotor();
            for (int a = 0; a < 3; a++)
            {
                const btScalar cur = lm->m_currentLinearDiff[a];
                btScalar over = 0;
                if (lm->m_lowerLimit[a] <= lm->m_upperLimit[a])
                {
                    if (cur < lm->m_lowerLimit[a]) over = lm->m_lowerLimit[a] - cur;
                    else if (cur > lm->m_upperLimit[a]) over = cur - lm->m_upperLimit[a];
                }
                if (over > 0) f.lin = std::max(f.lin, (float)(over * kMmPerUnit));
            }
        }
        // --- jitter: second difference of each joint's relative rotation, degrees ---
        // Input motion cancels because the parent drives the child: what is left is how much the
        // child wobbles against its own parent from frame to frame. This is the number that says
        // "the skirt shivers" without being fooled by a bone that is simply being carried around.
        if (Jit().size() < (size_t)world->getNumConstraints()) Jit().resize((size_t)world->getNumConstraints());
        for (int i = 0; i < world->getNumConstraints(); i++)
        {
            btTypedConstraint* c = world->getConstraint(i);
            if (!c || !c->getRigidBodyA().isActive() || !c->getRigidBodyB().isActive()) continue;
            if (c->getRigidBodyA().isStaticOrKinematicObject() && c->getRigidBodyB().isStaticOrKinematicObject())
                continue;
            const btVector3 rv = RelRotVec(c->getRigidBodyA().getWorldTransform(), c->getRigidBodyB().getWorldTransform());
            JitState& st = Jit()[(size_t)i];
            if (st.have >= 2)
            {
                const btVector3 d = rv - st.rv1 * btScalar(2) + st.rv0;
                f.jit = std::max(f.jit, (float)d.length());
            }
            st.rv0 = st.rv1;
            st.rv1 = rv;
            if (st.have < 2) st.have++;
        }

        Frames().push_back(f);
    }

    struct Stats
    {
        float mean = 0, p99 = 0, max = 0;
    };

    inline Stats Summarize(std::vector<float> v)
    {
        Stats s;
        if (v.empty()) return s;
        std::sort(v.begin(), v.end());
        double sum = 0;
        for (float x : v) sum += x;
        s.mean = (float)(sum / v.size());
        s.p99 = v[(size_t)((v.size() - 1) * 0.99)];
        s.max = v.back();
        return s;
    }
}

#endif   // MMDB_DIAG_H_