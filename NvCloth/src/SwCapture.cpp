#include "SceneCaptureFields.h"
#include "SwCloth.h"

#include <climits>
#include <cstring>

namespace nv {
namespace cloth {
namespace capture {
namespace {

#if PX_WINDOWS_FAMILY
const unsigned int simdWidth = 8;
#else
const unsigned int simdWidth = 4;
#endif

template<class Archive, class ClothType>
void clothFields(Archive& ar, ClothType& s)
{
	sharedClothFields(ar, s);
	ar.field("mCurParticles", s.mCurParticles, simdWidth - 1);
	ar.field("mPrevParticles", s.mPrevParticles, simdWidth - 1);
	ar.field("mPhaseConfigs", s.mPhaseConfigs);
	ar.field("mMotionConstraints.mStart", s.mMotionConstraints.mStart, 3);
	ar.field("mMotionConstraints.mTarget", s.mMotionConstraints.mTarget, 3);
	ar.field("mSeparationConstraints.mStart", s.mSeparationConstraints.mStart, 3);
	ar.field("mSeparationConstraints.mTarget", s.mSeparationConstraints.mTarget, 3);
	ar.field("mParticleAccelerations", s.mParticleAccelerations);
	ar.field("mCapsuleIndices", s.mCapsuleIndices);
	ar.field("mStartCollisionSpheres", s.mStartCollisionSpheres);
	ar.field("mTargetCollisionSpheres", s.mTargetCollisionSpheres);
	ar.field("mConvexMasks", s.mConvexMasks);
	ar.field("mStartCollisionPlanes", s.mStartCollisionPlanes);
	ar.field("mTargetCollisionPlanes", s.mTargetCollisionPlanes);
	ar.field("mStartCollisionTriangles", s.mStartCollisionTriangles);
	ar.field("mTargetCollisionTriangles", s.mTargetCollisionTriangles);
	ar.field("mVirtualParticleIndices", s.mVirtualParticleIndices);
	ar.field("mVirtualParticleWeights", s.mVirtualParticleWeights);
	ar.field("mNumVirtualParticles", s.mNumVirtualParticles);
	ar.field("mSelfCollisionIndices", s.mSelfCollisionIndices);
	ar.field("mRestPositions", s.mRestPositions);
}

template<class Archive, class FabricType>
void fabricFields(Archive& ar, FabricType& s)
{
	ar.field("mNumParticles", s.mNumParticles);
	ar.field("mPhases", s.mPhases);
	ar.field("mSets", s.mSets);
	ar.field("mRestvalues", s.mRestvalues);
	ar.field("mStiffnessValues", s.mStiffnessValues);
	ar.field("mIndices", s.mIndices);
	ar.field("mTethers", s.mTethers);
	ar.field("mTetherLengthScale", s.mTetherLengthScale);
	ar.field("mTriangles", s.mTriangles);
	ar.field("mOriginalNumRestvalues", s.mOriginalNumRestvalues);
}

template<class Values>
bool indicesBelow(const Values& values, uint32_t limit)
{
	for (uint32_t i = 0; i < values.size(); ++i)
		if (values[i] >= limit)
			return false;
	return true;
}

bool validFabric(const SwFabric& f)
{
	const uint32_t n = f.mNumParticles;
	const uint32_t edges = f.mRestvalues.size();
	if (!n || n > USHRT_MAX - (simdWidth - 1) || !edges || f.mSets.size() < 2 ||
	    f.mSets.front() || f.mSets.back() != edges || f.mPhases.empty() ||
	    f.mOriginalNumRestvalues > edges || size_t(edges) * 2 != f.mIndices.size() ||
	    (f.mStiffnessValues.size() && f.mStiffnessValues.size() != edges) ||
	    f.mTriangles.size() % 3 || f.mTethers.size() % n)
		return false;
	for (uint32_t i = 1; i < f.mSets.size(); ++i)
		if (f.mSets[i] < f.mSets[i-1] || f.mSets[i] % simdWidth)
			return false;
	for (uint32_t i = 0; i < f.mTethers.size(); ++i)
		if (f.mTethers[i].mAnchor >= n)
			return false;
	return indicesBelow(f.mPhases, f.mSets.size() - 1) && indicesBelow(f.mIndices, n + simdWidth - 1) &&
	       indicesBelow(f.mTriangles, n);
}

bool optionalArraySize(uint32_t actual, uint32_t expected)
{
	return actual == 0 || actual == expected;
}

bool validateCloth(SwCloth& s)
{
	const uint32_t n = s.mFabric.mNumParticles;
	const uint32_t spheres = s.mStartCollisionSpheres.size(), planes = s.mStartCollisionPlanes.size();
	const uint32_t triangleVerts = s.mStartCollisionTriangles.size();
	if (s.mCurParticles.size() != n || s.mPrevParticles.size() != n ||
	    !optionalArraySize(s.mMotionConstraints.mStart.size(), n) ||
	    !optionalArraySize(s.mMotionConstraints.mTarget.size(), s.mMotionConstraints.mStart.size()) ||
	    !optionalArraySize(s.mSeparationConstraints.mStart.size(), n) ||
	    !optionalArraySize(s.mSeparationConstraints.mTarget.size(), s.mSeparationConstraints.mStart.size()) ||
	    !optionalArraySize(s.mParticleAccelerations.size(), n) || !optionalArraySize(s.mRestPositions.size(), n) ||
	    spheres > 32 || planes > 32 || s.mCapsuleIndices.size() > 32 || s.mConvexMasks.size() > 32 ||
	    !optionalArraySize(s.mTargetCollisionSpheres.size(), spheres) ||
	    !optionalArraySize(s.mTargetCollisionPlanes.size(), planes) ||
	    triangleVerts % 3 || !optionalArraySize(s.mTargetCollisionTriangles.size(), triangleVerts) ||
	    s.mVirtualParticleIndices.size() % 4)
		return false;
	for (uint32_t i = 0; i < s.mPhaseConfigs.size(); ++i)
		if (s.mPhaseConfigs[i].mPhaseIndex >= s.mFabric.mPhases.size())
			return false;
	for (uint32_t i = 0; i < s.mCapsuleIndices.size(); ++i)
		if (s.mCapsuleIndices[i].first >= spheres || s.mCapsuleIndices[i].second >= spheres)
			return false;
	for (uint32_t i = 0; i < s.mConvexMasks.size(); ++i)
		if (!s.mConvexMasks[i] || (planes < 32 && (s.mConvexMasks[i] >> planes)))
			return false;
	uint32_t numVirtualParticles = 0;
	for (uint32_t i = 0; i < s.mVirtualParticleIndices.size(); ++i)
	{
		const Vec4us& v = s.mVirtualParticleIndices[i];
		if (v.x >= n + 3 || v.y >= n + 3 || v.z >= n + 3 || v.w >= s.mVirtualParticleWeights.size())
			return false;
		if (v.x < n) ++numVirtualParticles;
	}
	// Older snapshots stored a zero count even when the SIMD schedule had real entries.
	// Recompute from the schedule on deltas too, as the old count never changed.
	s.mNumVirtualParticles = numVirtualParticles;
	return indicesBelow(s.mSelfCollisionIndices, n);
}

} // namespace

void getState(const SwCloth& cloth, Fields& fields)
{
	Save archive = { fields };
	clothFields(archive, cloth);
}

bool setState(SwCloth& cloth, const Fields& fields)
{
	Restore archive = { fields, 0, true };
	clothFields(archive, cloth);
	return archive.complete() && validateCloth(cloth);
}

void getFabric(const SwFabric& fabric, Fields& fields)
{
	Save archive = { fields };
	fabricFields(archive, fabric);
}

bool setFabric(SwFabric& fabric, const Fields& fields)
{
	Restore archive = { fields, 0, true };
	fabricFields(archive, fabric);
	return archive.complete() && validFabric(fabric);
}

} // namespace capture
} // namespace cloth
} // namespace nv
