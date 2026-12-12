#if NV_CLOTH_ENABLE_CUDA

#include "../SceneCaptureFields.h"
#include "CuCloth.h"
#include "CuFabric.h"

namespace nv {
namespace cloth {
namespace capture {
namespace {

struct CuSave : Save
{
	explicit CuSave(Fields& target) : Save{target}, ok(true) {}
	bool ok;
	using Save::field;

	void deviceBytes(const char* name, CUdeviceptr address, size_t size)
	{
		Bytes& dest = fields[name];
		dest.resize(size);
		if (size && cuMemcpyDtoH(dest.data(), address, size) != CUDA_SUCCESS)
			ok = false;
	}

	template<class T>
	void field(const char* name, const CuDeviceVector<T>& data)
	{
		deviceBytes(name, data.begin().dev(), data.size() * sizeof(T));
	}

	template<class T, unsigned Flags>
	void field(const char* name, const CuHostVectorImpl<T, Flags>& data)
	{
		bytes(name, data.begin(), size_t(data.size()) * sizeof(T));
	}

};

struct CuRestore : Restore
{
	explicit CuRestore(const Fields& source) : Restore{source, 0, true} {}
	using Restore::field;

	template<class T>
	void field(const char* name, CuDeviceVector<T>& data)
	{
		const Bytes* value = find(name);
		if (!value)
			return;
		if (value->size() % sizeof(T) || value->size() > UINT_MAX)
		{
			valid = false;
			return;
		}
		data.resize(value->size() / sizeof(T));
		if (!value->empty() && cuMemcpyHtoD(data.begin().dev(), value->data(), value->size()) != CUDA_SUCCESS)
			valid = false;
	}

	template<class T, unsigned Flags>
	void field(const char* name, CuHostVectorImpl<T, Flags>& data)
	{
		ps::Array<T, CuHostAllocator<T, Flags> >& base = data;
		Restore::field(name, base);
	}
};

template<class Archive, class C>
void clothArrays(Archive& ar, C& c)
{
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
	ar.field("mRestPositions", c.mRestPositions);
}

void saveConstraints(CuSave& ar, const char* start, const char* target, const CuConstraints& c)
{
	// The kernel copies a pending host edit into target, or into start on the
	// first assignment. That device allocation may still be uninitialized.
	if (!c.mHostCopy.empty() && c.mTarget.empty() && !c.mStart.empty())
		ar.field(start, c.mHostCopy);
	else
		ar.field(start, c.mStart);
	if (!c.mHostCopy.empty() && !c.mTarget.empty())
		ar.field(target, c.mHostCopy);
	else
		ar.field(target, c.mTarget);
}

void restoreConstraints(CuRestore& ar, const char* start, const char* target, CuConstraints& c)
{
	ar.field(start, c.mStart);
	ar.field(target, c.mTarget);
	if (ar.fields.count(start) || ar.fields.count(target))
		c.mHostCopy.resize(0);
}

template<class T>
Range<const T> rangeOf(const T* data, size_t n)
{
	return n ? Range<const T>(data, data + n) : Range<const T>();
}

template<class T>
bool readArray(const Fields& fields, const char* name, typename Vector<T>::Type& out)
{
	Fields::const_iterator it = fields.find(name);
	if (it == fields.end() || it->second.size() % sizeof(T) || it->second.size() > UINT_MAX)
		return false;
	out.resizeUninitialized(uint32_t(it->second.size() / sizeof(T)));
	if (!out.empty())
		std::memcpy(out.begin(), it->second.data(), it->second.size());
	return true;
}

bool optionalSize(size_t n, size_t expected) { return !n || n == expected; }

bool validArrays(const CuCloth& c)
{
	const uint32_t n = c.mNumParticles, planes = c.mStartCollisionPlanes.size(), spheres = c.mStartCollisionSpheres.size();
	if (planes > 32 || spheres > 32 || c.mCapsuleIndices.size() > 32 || c.mConvexMasks.size() > 32 ||
	    !optionalSize(c.mTargetCollisionSpheres.size(), spheres) || !optionalSize(c.mTargetCollisionPlanes.size(), planes) ||
	    c.mStartCollisionTriangles.size() % 3 || c.mStartCollisionTriangles.size() > 1500 ||
	    !optionalSize(c.mTargetCollisionTriangles.size(), c.mStartCollisionTriangles.size()) ||
	    !optionalSize(c.mMotionConstraints.mStart.size(), n) ||
	    !optionalSize(c.mMotionConstraints.mTarget.size(), c.mMotionConstraints.mStart.size()) ||
	    !optionalSize(c.mSeparationConstraints.mStart.size(), n) ||
	    !optionalSize(c.mSeparationConstraints.mTarget.size(), c.mSeparationConstraints.mStart.size()) ||
	    !optionalSize(c.mParticleAccelerations.size(), n) ||
	    !optionalSize(c.mParticleAccelerationsHostCopy.size(), c.mParticleAccelerations.size()) ||
	    !optionalSize(c.mRestPositions.size(), n))
		return false;
	for (uint32_t i = 0; i < c.mCapsuleIndices.size(); ++i)
		if (c.mCapsuleIndices[i].first >= spheres || c.mCapsuleIndices[i].second >= spheres)
			return false;
	for (uint32_t i = 0; i < c.mConvexMasks.size(); ++i)
		if (!c.mConvexMasks[i] || (planes < 32 && (c.mConvexMasks[i] >> planes)))
			return false;
	return true;
}

bool validVirtualParticles(const CuCloth& c)
{
	// These arrays have device-native scheduling/order. Check indices before launching.
	std::vector<Vec4us> indices(c.mVirtualParticleIndices.size());
	std::vector<uint32_t> sets(c.mVirtualParticleSetSizes.size());
	if ((!indices.empty() && cuMemcpyDtoH(indices.data(), c.mVirtualParticleIndices.begin().dev(),
	                                      indices.size() * sizeof(Vec4us)) != CUDA_SUCCESS) ||
	    (!sets.empty() && cuMemcpyDtoH(sets.data(), c.mVirtualParticleSetSizes.begin().dev(),
	                                   sets.size() * sizeof(uint32_t)) != CUDA_SUCCESS))
		return false;
	uint64_t total = 0;
	for (size_t i = 0; i < sets.size(); ++i)
		total += sets[i];
	for (size_t i = 0; i < indices.size(); ++i)
	{
		const Vec4us& v = indices[i];
		if (v.x >= c.mNumParticles || v.y >= c.mNumParticles || v.z >= c.mNumParticles ||
		    v.w >= c.mVirtualParticleWeights.size())
			return false;
	}
	return total == indices.size();
}

} // namespace

bool getState(const CuCloth& c, Fields& fields)
{
	CuContextLock lock(c.mFactory);
	CuSave ar(fields);
	ar.ok = cuCtxSynchronize() == CUDA_SUCCESS;
	sharedClothFields(ar, c);
	ar.field("mClothDataDirty", c.mClothDataDirty);
	clothArrays(ar, c);
	ar.field("mPhaseConfigs", c.mHostPhaseConfigs);
	ar.field("mSelfCollisionIndices", c.mSelfCollisionIndices);
	saveConstraints(ar, "mMotionConstraints.mStart", "mMotionConstraints.mTarget", c.mMotionConstraints);
	saveConstraints(ar, "mSeparationConstraints.mStart", "mSeparationConstraints.mTarget", c.mSeparationConstraints);
	// The public acceleration extractor reads this persistent host buffer.
	ar.field("mParticleAccelerationsHostCopy", c.mParticleAccelerationsHostCopy);
	if (!c.mParticleAccelerationsHostCopy.empty() && !c.mParticleAccelerations.empty())
		ar.field("mParticleAccelerations", c.mParticleAccelerationsHostCopy);
	else
		ar.field("mParticleAccelerations", c.mParticleAccelerations);

	const size_t size = size_t(c.mNumParticles) * sizeof(physx::PxVec4);
	if (c.mDeviceParticlesDirty)
	{
		ar.bytes("mCurParticles", c.mParticlesHostCopy.begin(), size);
		ar.bytes("mPrevParticles", c.mParticlesHostCopy.begin() + c.mNumParticles, size);
	}
	else
	{
		ar.deviceBytes("mCurParticles", c.mParticles.begin().dev(), size);
		ar.deviceBytes("mPrevParticles", c.mParticles.begin().dev() + size, size);
	}
	return ar.ok;
}

bool setState(CuCloth& c, const Fields& fields)
{
	CuContextLock lock(c.mFactory);
	CuRestore ar(fields);
	sharedClothFields(ar, c);
	ar.field("mClothDataDirty", c.mClothDataDirty);
	clothArrays(ar, c);
	restoreConstraints(ar, "mMotionConstraints.mStart", "mMotionConstraints.mTarget", c.mMotionConstraints);
	restoreConstraints(ar, "mSeparationConstraints.mStart", "mSeparationConstraints.mTarget", c.mSeparationConstraints);
	ar.field("mParticleAccelerations", c.mParticleAccelerations);
	ar.field("mParticleAccelerationsHostCopy", c.mParticleAccelerationsHostCopy);

	if (fields.count("mPhaseConfigs"))
	{
		Vector<PhaseConfig>::Type configs;
		ar.field("mPhaseConfigs", configs);
		for (uint32_t i = 0; i < configs.size(); ++i)
			if (configs[i].mPhaseIndex >= c.mFabric.getNumPhases())
				return false;
		// Device phase configs contain pointers into this replay's Fabric.
		c.setPhaseConfigInternal(rangeOf(configs.begin(), configs.size()));
	}
	if (fields.count("mSelfCollisionIndices"))
	{
		ar.field("mSelfCollisionIndices", c.mSelfCollisionIndicesHost);
		for (uint32_t i = 0; i < c.mSelfCollisionIndicesHost.size(); ++i)
			if (c.mSelfCollisionIndicesHost[i] >= c.mNumParticles)
				return false;
		c.mSelfCollisionIndices = c.mSelfCollisionIndicesHost;
		c.mSelfCollisionData.resize(0); // updateClothData derives the scratch size
	}

	const Bytes* cur = ar.find("mCurParticles");
	const Bytes* prev = ar.find("mPrevParticles");
	const size_t size = size_t(c.mNumParticles) * sizeof(physx::PxVec4);
	if ((cur && cur->size() != size) || (prev && prev->size() != size))
		return false;
	if (cur || prev)
	{
		c.syncDeviceParticles(); // preserve the other half, including inter-cloth edits
		if ((cur && cuMemcpyHtoD(c.mParticles.begin().dev(), cur->data(), size) != CUDA_SUCCESS) ||
		    (prev && cuMemcpyHtoD(c.mParticles.begin().dev() + size, prev->data(), size) != CUDA_SUCCESS))
			return false;
		c.mHostParticlesDirty = true;
	}

	if ((fields.count("mVirtualParticleIndices") || fields.count("mVirtualParticleWeights") ||
	     fields.count("mVirtualParticleSetSizes")) && !validVirtualParticles(c))
		return false;
	// CuSolver detects a newly inserted cloth by its particle pointer. For
	// later steps preserve the recorded invalidation behavior of the host APIs.
	return ar.complete() && validArrays(c);
}

bool getFabric(const CuFabric& f, Fields& fields)
{
	CuContextLock lock(f.mFactory);
	CuSave ar(fields);
	ar.field("mNumParticles", f.mNumParticles);
	ar.field("mPhases", f.mPhases);
	ar.field("mSets", f.mSets);
	ar.field("mRestvalues", f.mRestvalues);
	ar.field("mStiffnessValues", f.mStiffnessValues);
	ar.field("mIndices", f.mIndices);
	ar.field("mTethers", f.mTethers);
	ar.field("mTetherLengthScale", f.mTetherLengthScale);
	ar.field("mTriangles", f.mTriangles);
	return ar.ok;
}

Fabric* createCuCaptureFabric(Factory& factory, uint32_t n, const Fields& fields)
{
	Vector<uint32_t>::Type phases, sets;
	Vector<float>::Type rest, stiffness;
	Vector<uint16_t>::Type indices, triangles;
	Vector<CuTether>::Type packed;
	Vector<uint32_t>::Type particleCount;
	Vector<float>::Type scale;
	if (factory.getPlatform() != Platform::CUDA || !n || fields.size() != 9 ||
	    !readArray<uint32_t>(fields, "mNumParticles", particleCount) || particleCount.size() != 1 || particleCount[0] != n ||
	    !readArray<uint32_t>(fields, "mPhases", phases) || phases.empty() ||
	    !readArray<uint32_t>(fields, "mSets", sets) || sets.size() < 2 || sets[0] || !sets[1] ||
	    !readArray<float>(fields, "mRestvalues", rest) || sets.back() != rest.size() ||
	    !readArray<float>(fields, "mStiffnessValues", stiffness) || !optionalSize(stiffness.size(), rest.size()) ||
	    !readArray<uint16_t>(fields, "mIndices", indices) || indices.size() != uint64_t(rest.size()) * 2 ||
	    !readArray<uint16_t>(fields, "mTriangles", triangles) || triangles.size() % 3 ||
	    !readArray<CuTether>(fields, "mTethers", packed) || packed.size() % n ||
	    !readArray<float>(fields, "mTetherLengthScale", scale) || scale.size() != 1)
		return NULL;
	for (uint32_t i = 0; i < phases.size(); ++i)
		if (phases[i] >= sets.size() - 1)
			return NULL;
	for (uint32_t i = 1; i < sets.size(); ++i)
		if (sets[i-1] > sets[i])
			return NULL;

	Vector<uint32_t>::Type wideIndices, wideTriangles;
	for (uint32_t i = 0; i < indices.size(); ++i)
	{
		if (indices[i] >= n) return NULL;
		wideIndices.pushBack(indices[i]);
	}
	for (uint32_t i = 0; i < triangles.size(); ++i)
	{
		if (triangles[i] >= n) return NULL;
		wideTriangles.pushBack(triangles[i]);
	}
	for (uint32_t i = 0; i < packed.size(); ++i)
		if (packed[i].mAnchor >= n)
			return NULL;

	// Construct from the topology so every phase points to the right device
	// allocation. Restore packed tethers directly to avoid a second quantization.
	CuFabric* fabric = static_cast<CuFabric*>(factory.createFabric(n, rangeOf(phases.begin(), phases.size()),
	    rangeOf(sets.begin() + 1, sets.size() - 1), rangeOf(rest.begin(), rest.size()),
	    rangeOf(stiffness.begin(), stiffness.size()), rangeOf(wideIndices.begin(), wideIndices.size()),
	    Range<const uint32_t>(), Range<const float>(), rangeOf(wideTriangles.begin(), wideTriangles.size())));
	if (fabric)
	{
		CuContextLock lock(fabric->mFactory);
		fabric->mTethers = packed;
		fabric->mTetherLengthScale = scale[0];
	}
	return fabric;
}

bool setFabric(CuFabric& f, const Fields& fields)
{
	CuContextLock lock(f.mFactory);
	// Only rest values and the tether scale can change on an existing fabric.
	// Updating existing device storage preserves pointers baked into phase configs.
	Fields existing;
	for (Fields::const_iterator it = fields.begin(); it != fields.end(); ++it)
	{
		if (it->first == "mTetherLengthScale")
		{
			if (it->second.size() != sizeof(float)) return false;
			std::memcpy(&f.mTetherLengthScale, it->second.data(), sizeof(float));
		}
		else if (it->first == "mRestvalues")
		{
			if (it->second.size() != f.mRestvalues.size() * sizeof(float) ||
			    cuMemcpyHtoD(f.mRestvalues.begin().dev(), it->second.data(), it->second.size()) != CUDA_SUCCESS)
				return false;
		}
		else
		{
			if (existing.empty() && !getFabric(f, existing)) return false;
			Fields::const_iterator original = existing.find(it->first);
			if (original == existing.end() || original->second != it->second) return false;
		}
	}
	return true;
}

} // namespace capture
} // namespace cloth
} // namespace nv

#endif
