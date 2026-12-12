#pragma once
#include "SceneCaptureState.h"
#include "MovingAverage.h"
#include "SwFabric.h"
#include <climits>
#include <cstring>

namespace nv {
namespace cloth {
namespace capture {

// Fields use the CPU backend layout of this build. Aligned buffers are restored
// through their original allocator, never by installing pointers from the file.
struct Save
{
	Fields& fields;

	void bytes(const char* name, const void* src, size_t length)
	{
		Bytes& dest = fields[name];
		dest.resize(length);
		if (length)
			std::memcpy(dest.data(), src, length);
	}

	template<class T>
	void field(const char* name, const T& value) { bytes(name, &value, sizeof(value)); }

	template<class T, class A>
	void field(const char* name, const ps::Array<T,A>& values, unsigned int = 0)
	{
		bytes(name, values.begin(), size_t(values.size()) * sizeof(T));
	}

	void field(const char* name, const MovingAverage& average)
	{
		// Zero unused slots. Some have never been written by MovingAverage.
		Bytes& dest = fields[name];
		const uint32_t header[] = { average.sampleBegin(), average.sampleCount() };
		dest.assign(sizeof(header) + size_t(average.size()) * sizeof(float), 0);
		std::memcpy(dest.data(), header, sizeof(header));
		average.copySamples(dest.data() + sizeof(header));
	}

	void field(const char* name, const Vector<SwTether>::Type& tethers)
	{
		// SwTether has two padding bytes between the anchor and length.
		Bytes& dest = fields[name];
		dest.resize(size_t(tethers.size()) * 8);
		for (uint32_t i = 0; i < tethers.size(); ++i)
		{
			const uint32_t anchor = tethers[i].mAnchor;
			std::memcpy(dest.data() + size_t(i) * 8, &anchor, 4);
			std::memcpy(dest.data() + size_t(i) * 8 + 4, &tethers[i].mLength, 4);
		}
	}
};

struct Restore
{
	const Fields& fields;
	size_t found;
	bool valid;

	const Bytes* find(const char* name)
	{
		Fields::const_iterator it = fields.find(name);
		if (it == fields.end())
			return NULL;
		++found;
		return &it->second;
	}

	template<class T>
	void field(const char* name, T& value)
	{
		const Bytes* data = find(name);
		if (!data)
			return;
		if (data->size() != sizeof(T))
			valid = false;
		else
			std::memcpy(&value, data->data(), sizeof(T));
	}

	void field(const char* name, bool& value)
	{
		const Bytes* data = find(name);
		if (!data)
			return;
		if (data->size() != 1 || (*data)[0] > 1)
			valid = false;
		else
			value = (*data)[0] != 0;
	}

	template<class T, class A>
	void field(const char* name, ps::Array<T,A>& values, unsigned int spare = 0)
	{
		const Bytes* data = find(name);
		if (!data)
			return;
		size_t count = data->size() / sizeof(T);
		if (data->size() % sizeof(T) || count > (UINT_MAX / sizeof(T)) - spare)
		{
			valid = false;
			return;
		}
		values.reserve(uint32_t(count) + spare);
		values.resizeUninitialized(uint32_t(count));
		if (count)
			std::memcpy(values.begin(), data->data(), data->size());
		if (spare)
			std::memset(static_cast<void*>(values.end()), 0, size_t(spare) * sizeof(T));
	}

	void field(const char* name, MovingAverage& average)
	{
		const Bytes* data = find(name);
		if (!data)
			return;
		uint32_t header[2];
		if (data->size() < sizeof(header) + sizeof(float) || data->size() % sizeof(float))
		{
			valid = false;
			return;
		}
		size_t capacity = (data->size() - sizeof(header)) / sizeof(float);
		std::memcpy(header, data->data(), sizeof(header));
		if (capacity > INT_MAX || header[0] >= capacity || header[1] > capacity)
			valid = false;
		else
			average.restoreSamples(data->data() + sizeof(header), header[0], header[1], uint32_t(capacity));
	}

	void field(const char* name, Vector<SwTether>::Type& tethers)
	{
		const Bytes* data = find(name);
		if (!data)
			return;
		size_t count = data->size() / 8;
		if (data->size() % 8 || count > UINT_MAX / sizeof(SwTether) - 2)
		{
			valid = false;
			return;
		}
		tethers.reserve(uint32_t(count) + 2); // solver uses unaligned SIMD loads
		tethers.resizeUninitialized(uint32_t(count));
		for (uint32_t i = 0; i < count; ++i)
		{
			uint32_t anchor;
			std::memcpy(&anchor, data->data() + size_t(i) * 8, 4);
			if (anchor > USHRT_MAX)
			{
				valid = false;
				return;
			}
			tethers[i].mAnchor = uint16_t(anchor);
			std::memcpy(&tethers[i].mLength, data->data() + size_t(i) * 8 + 4, 4);
		}
	}

	bool complete() const { return valid && found == fields.size(); }
};

template<class Archive, class ClothType>
void sharedClothFields(Archive& ar, ClothType& s)
{
	ar.field("mParticleBoundsCenter", s.mParticleBoundsCenter);
	ar.field("mParticleBoundsHalfExtent", s.mParticleBoundsHalfExtent);
	ar.field("mGravity", s.mGravity);
	ar.field("mLogDamping", s.mLogDamping);
	ar.field("mLinearLogDrag", s.mLinearLogDrag);
	ar.field("mAngularLogDrag", s.mAngularLogDrag);
	ar.field("mLinearInertia", s.mLinearInertia);
	ar.field("mAngularInertia", s.mAngularInertia);
	ar.field("mCentrifugalInertia", s.mCentrifugalInertia);
	ar.field("mSolverFrequency", s.mSolverFrequency);
	ar.field("mStiffnessFrequency", s.mStiffnessFrequency);
	ar.field("mTargetMotion", s.mTargetMotion);
	ar.field("mCurrentMotion", s.mCurrentMotion);
	ar.field("mLinearVelocity", s.mLinearVelocity);
	ar.field("mAngularVelocity", s.mAngularVelocity);
	ar.field("mIgnoreVelocityDiscontinuityNextFrame", s.mIgnoreVelocityDiscontinuityNextFrame);
	ar.field("mPrevIterDt", s.mPrevIterDt);
	ar.field("mIterDtAvg", s.mIterDtAvg);
	ar.field("mWind", s.mWind);
	ar.field("mDragLogCoefficient", s.mDragLogCoefficient);
	ar.field("mLiftLogCoefficient", s.mLiftLogCoefficient);
	ar.field("mFluidDensity", s.mFluidDensity);
	ar.field("mSleepTestInterval", s.mSleepTestInterval);
	ar.field("mSleepAfterCount", s.mSleepAfterCount);
	ar.field("mSleepThreshold", s.mSleepThreshold);
	ar.field("mSleepPassCounter", s.mSleepPassCounter);
	ar.field("mSleepTestCounter", s.mSleepTestCounter);
	ar.field("mTetherConstraintLogStiffness", s.mTetherConstraintLogStiffness);
	ar.field("mTetherConstraintScale", s.mTetherConstraintScale);
	ar.field("mMotionConstraintScale", s.mMotionConstraintScale);
	ar.field("mMotionConstraintBias", s.mMotionConstraintBias);
	ar.field("mMotionConstraintLogStiffness", s.mMotionConstraintLogStiffness);
	ar.field("mEnableContinuousCollision", s.mEnableContinuousCollision);
	ar.field("mCollisionMassScale", s.mCollisionMassScale);
	ar.field("mFriction", s.mFriction);
	ar.field("mSelfCollisionDistance", s.mSelfCollisionDistance);
	ar.field("mSelfCollisionLogStiffness", s.mSelfCollisionLogStiffness);
}

} // namespace capture
} // namespace cloth
} // namespace nv
