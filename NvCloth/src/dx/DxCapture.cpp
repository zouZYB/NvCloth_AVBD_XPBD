#if NV_CLOTH_ENABLE_DX11
#include "DxCloth.h"
#include "../SceneCaptureFields.h"
#include <algorithm>

namespace nv { namespace cloth { namespace capture {
namespace {
using physx::PxVec4;

// The byte offset is essential: multiple cloths share each DX buffer.
struct DxSave : Save
{
	const DxFactory& factory;
	DxSave(Fields& fields, const DxFactory& f) : Save{fields}, factory(f) {}
	using Save::field;
	template<class T> void field(const char* name, const DxBatchedVector<T>& v)
	{
		Bytes& dst = fields[name];
		dst.resize(size_t(v.size()) * sizeof(T));
		if (!dst.empty())
			factory.copyToHost(dst.data(), v.buffer(), uint32_t(v.mOffset * sizeof(T)), uint32_t(dst.size()));
	}
};

struct DxRestore : Restore
{
	explicit DxRestore(const Fields& f) : Restore{f, 0, true} {}
	using Restore::field;
	template<class T> void field(const char* name, DxBatchedVector<T>& v)
	{
		if (!fields.count(name))
			return;
		typename Vector<T>::Type tmp;
		Restore::field(name, tmp);
		if (valid)
			v = tmp;
	}
};

template<class Archive, class C> void clothArrays(Archive& ar, C& c)
{
	ar.field("mMotionConstraints.mHostCopy", c.mMotionConstraints.mHostCopy);
	ar.field("mSeparationConstraints.mHostCopy", c.mSeparationConstraints.mHostCopy);
	ar.field("mParticleAccelerations", c.mParticleAccelerationsHostCopy);
	ar.field("mCapsuleIndices", c.mCapsuleIndices);
	ar.field("mStartCollisionSpheres", c.mStartCollisionSpheres);
	ar.field("mTargetCollisionSpheres", c.mTargetCollisionSpheres);
	ar.field("mConvexMasks", c.mConvexMasks);
	ar.field("mStartCollisionPlanes", c.mStartCollisionPlanes);
	ar.field("mTargetCollisionPlanes", c.mTargetCollisionPlanes);
	ar.field("mStartCollisionTriangles", c.mStartCollisionTriangles);
	ar.field("mTargetCollisionTriangles", c.mTargetCollisionTriangles);
	ar.field("mVirtualParticleSetSizes", c.mVirtualParticleSetSizes);
	ar.field("mVirtualParticleIndices", c.mVirtualParticleIndices);
	ar.field("mVirtualParticleWeights", c.mVirtualParticleWeights);
	ar.field("mSelfCollisionIndices", c.mSelfCollisionIndicesHost);
	ar.field("mRestPositions", c.mRestPositions);
}

void saveConstraint(DxSave& ar, const char* name, const DxBatchedVector<PxVec4>& v,
                    const DxConstraints& constraints, bool pendingUpload)
{
	// A freshly allocated start/target has no contents until beginFrame uploads the host range.
	if (pendingUpload && !constraints.mHostCopy.empty() && !v.empty())
		ar.field(name, constraints.mHostCopy);
	else
		ar.field(name, v);
}

void saveParticles(const DxCloth& c, Save& ar)
{
	const auto& v = c.mDeviceParticlesDirty ? c.mParticlesHostCopy : c.mParticles;
	uint32_t bytes = c.mNumParticles * sizeof(PxVec4);
	uint32_t offset = v.mOffset * sizeof(PxVec4);
	Bytes& current = ar.fields["mCurParticles"];
	Bytes& previous = ar.fields["mPrevParticles"];
	current.resize(bytes);
	previous.resize(bytes);
	c.mFactory.copyToHost(current.data(), v.buffer(), offset, bytes);
	c.mFactory.copyToHost(previous.data(), v.buffer(), offset + bytes, bytes);
}

bool restoreParticles(DxCloth& c, DxRestore& ar)
{
	const Bytes* cur = ar.find("mCurParticles");
	const Bytes* prev = ar.find("mPrevParticles");
	if (!cur && !prev)
		return true;
	const size_t size = size_t(c.mNumParticles) * sizeof(PxVec4);
	if ((cur && cur->size() != size) || (prev && prev->size() != size))
		return false;
	// Keep the other half current when the input contains only one changed buffer.
	if (!c.mDeviceParticlesDirty && (!cur || !prev))
		c.mParticlesHostCopy = c.mParticles;
	PxVec4* dst = c.mParticlesHostCopy.map(D3D11_MAP_WRITE);
	if (cur) std::memcpy(dst, cur->data(), size);
	if (prev) std::memcpy(dst + c.mNumParticles, prev->data(), size);
	c.mParticlesHostCopy.unmap();
	c.mHostParticlesDirty = false;
	c.mDeviceParticlesDirty = true;
	return true;
}

template<class Archive, class F> void fabricFields(Archive& ar, F& f)
{
	ar.field("mNumParticles", f.mNumParticles);
	ar.field("mPhases", f.mPhases);
	ar.field("mSets", f.mSets);
	ar.field("mConstraints", f.mConstraints);
	ar.field("mStiffnessValues", f.mStiffnessValues);
	ar.field("mTethers", f.mTethers);
	ar.field("mTetherLengthScale", f.mTetherLengthScale);
	ar.field("mTriangles", f.mTriangles);
	ar.field("mNumTriangles", f.mNumTriangles);
}

struct FabricData
{
	uint32_t mNumParticles;
	int mNumTriangles; // number of 16-bit triangle indices
	float mTetherLengthScale;
	Vector<uint32_t>::Type mPhases, mSets, mTriangles;
	Vector<DxConstraint>::Type mConstraints;
	Vector<float>::Type mStiffnessValues;
	Vector<DxTether>::Type mTethers;
};
template<class T, class A> Range<const T> asRange(const ps::Array<T,A>& v)
{
	return Range<const T>(v.begin(), v.end());
}
} // namespace

void getState(const DxCloth& c, Fields& fields)
{
	DxContextLock lock(c.mFactory);
	DxSave ar(fields, c.mFactory);
	sharedClothFields(ar, c);
	clothArrays(ar, c);
	ar.field("mPhaseConfigs", c.mHostPhaseConfigs);
	saveParticles(c, ar);
	saveConstraint(ar, "mMotionConstraints.mStart", c.mMotionConstraints.mStart, c.mMotionConstraints, c.mMotionConstraints.mTarget.empty());
	saveConstraint(ar, "mMotionConstraints.mTarget", c.mMotionConstraints.mTarget, c.mMotionConstraints, true);
	saveConstraint(ar, "mSeparationConstraints.mStart", c.mSeparationConstraints.mStart, c.mSeparationConstraints, c.mSeparationConstraints.mTarget.empty());
	saveConstraint(ar, "mSeparationConstraints.mTarget", c.mSeparationConstraints.mTarget, c.mSeparationConstraints, true);
}

bool setState(DxCloth& c, const Fields& fields)
{
	DxContextLock lock(c.mFactory);
	DxRestore ar(fields);
	sharedClothFields(ar, c);
	clothArrays(ar, c);
	if (!restoreParticles(c, ar))
		return false;
	ar.field("mMotionConstraints.mStart", c.mMotionConstraints.mStart);
	ar.field("mMotionConstraints.mTarget", c.mMotionConstraints.mTarget);
	ar.field("mSeparationConstraints.mStart", c.mSeparationConstraints.mStart);
	ar.field("mSeparationConstraints.mTarget", c.mSeparationConstraints.mTarget);
	if (fields.count("mPhaseConfigs"))
	{
		Vector<PhaseConfig>::Type configs;
		ar.field("mPhaseConfigs", configs);
		for (uint32_t i = 0; i < configs.size(); ++i)
			if (configs[i].mPhaseIndex >= c.mFabric.mPhases.size())
				return false;
		c.setPhaseConfigInternal(asRange(configs));
	}
	if (fields.count("mParticleAccelerations"))
		c.mParticleAccelerations.resize(c.mParticleAccelerationsHostCopy.size());
	if (fields.count("mSelfCollisionIndices"))
	{
		for (uint32_t i = 0; i < c.mSelfCollisionIndicesHost.size(); ++i)
			if (c.mSelfCollisionIndicesHost[i] >= c.mNumParticles)
				return false;
		c.mSelfCollisionIndices = c.mSelfCollisionIndicesHost;
		c.mSelfCollisionData.resize(0); // resized for this set by updateClothData
	}
	const uint32_t n = c.mNumParticles;
	const uint32_t perParticle[] = {c.mMotionConstraints.mStart.size(), c.mMotionConstraints.mTarget.size(),
	    c.mMotionConstraints.mHostCopy.size(), c.mSeparationConstraints.mStart.size(), c.mSeparationConstraints.mTarget.size(),
	    c.mSeparationConstraints.mHostCopy.size(), c.mParticleAccelerationsHostCopy.size(), c.mRestPositions.size()};
	for (uint32_t count : perParticle)
		if (count && count != n)
			return false;
	c.notifyChanged();
	return ar.complete();
}

void getFabric(const DxFabric& f, Fields& fields)
{
	DxContextLock lock(f.mFactory);
	DxSave ar(fields, f.mFactory);
	fabricFields(ar, f);
}

Fabric* createDxCaptureFabric(Factory& factory, uint32_t n, const Fields& fields)
{
	FabricData f = {};
	Restore ar = {fields, 0, true};
	fabricFields(ar, f);
	if (!ar.complete() || ar.found != 9 || !n || f.mNumParticles != n || f.mSets.empty() || !f.mSets.front() ||
	    f.mSets.back() != f.mConstraints.size() || !std::is_sorted(f.mSets.begin(), f.mSets.end()) ||
	    (!f.mStiffnessValues.empty() && f.mStiffnessValues.size() != f.mConstraints.size()) ||
	    f.mNumTriangles < 0 || f.mNumTriangles % 3 || (uint32_t(f.mNumTriangles) + 1) / 2 != f.mTriangles.size() ||
	    f.mTethers.size() % n)
		return nullptr;
	for (uint32_t i = 0; i < f.mPhases.size(); ++i)
		if (f.mPhases[i] >= f.mSets.size())
			return nullptr;
	for (uint32_t i = 0; i < uint32_t(f.mNumTriangles); ++i)
		if (((f.mTriangles[i / 2] >> (16 * (i % 2))) & 0xffffu) >= n)
			return nullptr;
	for (uint32_t i = 0; i < f.mTethers.size(); ++i)
		if (f.mTethers[i].mAnchor >= n)
			return nullptr;
	Vector<float>::Type lengths;
	Vector<uint32_t>::Type ids;
	for (uint32_t i = 0; i < f.mConstraints.size(); ++i)
	{
		const DxConstraint& edge = f.mConstraints[i];
		if (edge.mFirstIndex >= n || edge.mSecondIndex >= n)
			return nullptr;
		lengths.pushBack(edge.mRestvalue);
		ids.pushBack(edge.mFirstIndex);
		ids.pushBack(edge.mSecondIndex);
	}
	DxFabric* result = static_cast<DxFabric*>(factory.createFabric(n, asRange(f.mPhases), asRange(f.mSets), asRange(lengths),
	    asRange(f.mStiffnessValues), asRange(ids), Range<const uint32_t>(), Range<const float>(), Range<const uint32_t>()));
	if (result)
	{
		DxContextLock lock(result->mFactory);
		result->mTethers = f.mTethers; // already quantized
		result->mTetherLengthScale = f.mTetherLengthScale;
		result->mTriangles = f.mTriangles;
		result->mNumTriangles = f.mNumTriangles;
	}
	return result;
}

bool setFabric(DxFabric& f, const Fields& fields)
{
	// Only rest lengths and the tether scale can change during a fabric's lifetime.
	DxContextLock lock(f.mFactory);
	DxRestore ar(fields);
	if (fields.count("mConstraints") && fields.at("mConstraints").size() != size_t(f.mConstraints.size()) * sizeof(DxConstraint))
		return false;
	ar.field("mConstraints", f.mConstraints);
	ar.field("mTetherLengthScale", f.mTetherLengthScale);
	return ar.complete();
}
}}}
#endif
