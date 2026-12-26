// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#ifdef MOSS_OBJECT_STREAM

#include <Moss/Resources/ObjectStream/ObjectStreamBinaryIn.h>

MOSS_SUPPRESS_WARNINGS_BEGIN

ObjectStreamBinaryIn::ObjectStreamBinaryIn(istream &inStream) :
	ObjectStreamIn(inStream)
{
}

bool ObjectStreamBinaryIn::ReadDataType(EOSDataType &outType)
{
	uint32_t type;
	mStream.read((char *)&type, sizeof(type));
	if (mStream.fail()) return false;
	outType = (EOSDataType)type;
	return true;
}

bool ObjectStreamBinaryIn::ReadName(String &outName)
{
	return ReadPrimitiveData(outName);
}

bool ObjectStreamBinaryIn::ReadIdentifier(Identifier &outIdentifier)
{
	Identifier id;
	mStream.read((char *)&id, sizeof(id));
	if (mStream.fail()) return false;
	outIdentifier = id;
	return true;
}

bool ObjectStreamBinaryIn::ReadCount(uint32_t &outCount)
{
	uint32_t count;
	mStream.read((char *)&count, sizeof(count));
	if (mStream.fail()) return false;
	outCount = count;
	return true;
}

bool ObjectStreamBinaryIn::ReadPrimitiveData(uint8_t &outPrimitive)
{
	uint8_t primitive;
	mStream.read((char *)&primitive, sizeof(primitive));
	if (mStream.fail()) return false;
	outPrimitive = primitive;
	return true;
}

bool ObjectStreamBinaryIn::ReadPrimitiveData(uint16_t &outPrimitive) {
	uint16_t primitive;
	mStream.read((char *)&primitive, sizeof(primitive));
	if (mStream.fail()) return false;
	outPrimitive = primitive;
	return true;
}

bool ObjectStreamBinaryIn::ReadPrimitiveData(int &outPrimitive)
{
	int primitive;
	mStream.read((char *)&primitive, sizeof(primitive));
	if (mStream.fail()) return false;
	outPrimitive = primitive;
	return true;
}

bool ObjectStreamBinaryIn::ReadPrimitiveData(uint32_t &outPrimitive)
{
	uint32_t primitive;
	mStream.read((char *)&primitive, sizeof(primitive));
	if (mStream.fail()) return false;
	outPrimitive = primitive;
	return true;
}

bool ObjectStreamBinaryIn::ReadPrimitiveData(uint64_t &outPrimitive)
{
	uint64_t primitive;
	mStream.read((char *)&primitive, sizeof(primitive));
	if (mStream.fail()) return false;
	outPrimitive = primitive;
	return true;
}

bool ObjectStreamBinaryIn::ReadPrimitiveData(float &outPrimitive)
{
	float primitive;
	mStream.read((char *)&primitive, sizeof(primitive));
	if (mStream.fail()) return false;
	outPrimitive = primitive;
	return true;
}

bool ObjectStreamBinaryIn::ReadPrimitiveData(double &outPrimitive)
{
	double primitive;
	mStream.read((char *)&primitive, sizeof(primitive));
	if (mStream.fail()) return false;
	outPrimitive = primitive;
	return true;
}

bool ObjectStreamBinaryIn::ReadPrimitiveData(bool &outPrimitive)
{
	bool primitive;
	mStream.read((char *)&primitive, sizeof(primitive));
	if (mStream.fail()) return false;
	outPrimitive = primitive;
	return true;
}

bool ObjectStreamBinaryIn::ReadPrimitiveData(String &outPrimitive)
{
	// Read length or ID of string
	uint32_t len;
	if (!ReadPrimitiveData(len))
		return false;

	// Check empty string
	if (len == 0)
	{
		outPrimitive.clear();
		return true;
	}

	// Check if it is an ID in the string table
	if (len & 0x80000000)
	{
		StringTable::iterator i = mStringTable.find(len);
		if (i == mStringTable.end())
			return false;
		outPrimitive = i->second;
		return true;
	}

	// Read the string
	char *data = (char *)MOSS_STACK_ALLOC(len + 1);
	mStream.read(data, len);
	if (mStream.fail()) return false;
	data[len] = 0;
	outPrimitive = data;

	// Insert string in table
	mStringTable.try_emplace(mNextStringID, outPrimitive);
	mNextStringID++;
	return true;
}

bool ObjectStreamBinaryIn::ReadPrimitiveData(Float3 &outPrimitive)
{
	Float3 primitive;
	mStream.read((char *)&primitive, sizeof(Float3));
	if (mStream.fail()) return false;
	outPrimitive = primitive;
	return true;
}

bool ObjectStreamBinaryIn::ReadPrimitiveData(Float4 &outPrimitive)
{
	Float4 primitive;
	mStream.read((char *)&primitive, sizeof(Float4));
	if (mStream.fail()) return false;
	outPrimitive = primitive;
	return true;
}

bool ObjectStreamBinaryIn::ReadPrimitiveData(Double3 &outPrimitive)
{
	Double3 primitive;
	mStream.read((char *)&primitive, sizeof(Double3));
	if (mStream.fail()) return false;
	outPrimitive = primitive;
	return true;
}

bool ObjectStreamBinaryIn::ReadPrimitiveData(Vec3 &outPrimitive)
{
	Float3 primitive;
	mStream.read((char *)&primitive, sizeof(Float3));
	if (mStream.fail()) return false;
	outPrimitive = Vec3(primitive); // Use Float3 constructor so that we initialize W too
	return true;
}

bool ObjectStreamBinaryIn::ReadPrimitiveData(DVec3 &outPrimitive)
{
	Double3 primitive;
	mStream.read((char *)&primitive, sizeof(Double3));
	if (mStream.fail()) return false;
	outPrimitive = DVec3(primitive); // Use Float3 constructor so that we initialize W too
	return true;
}

bool ObjectStreamBinaryIn::ReadPrimitiveData(Vec4 &outPrimitive)
{
	Vec4 primitive;
	mStream.read((char *)&primitive, sizeof(primitive));
	if (mStream.fail()) return false;
	outPrimitive = primitive;
	return true;
}

bool ObjectStreamBinaryIn::ReadPrimitiveData(UVec4 &outPrimitive)
{
	UVec4 primitive;
	mStream.read((char *)&primitive, sizeof(primitive));
	if (mStream.fail()) return false;
	outPrimitive = primitive;
	return true;
}

bool ObjectStreamBinaryIn::ReadPrimitiveData(Quat &outPrimitive)
{
	Quat primitive;
	mStream.read((char *)&primitive, sizeof(primitive));
	if (mStream.fail()) return false;
	outPrimitive = primitive;
	return true;
}

bool ObjectStreamBinaryIn::ReadPrimitiveData(Mat44 &outPrimitive)
{
	Mat44 primitive;
	mStream.read((char *)&primitive, sizeof(primitive));
	if (mStream.fail()) return false;
	outPrimitive = primitive;
	return true;
}

bool ObjectStreamBinaryIn::ReadPrimitiveData(DMat44 &outPrimitive)
{
	Vec4 c0, c1, c2;
	DVec3 c3;
	if (!ReadPrimitiveData(c0) || !ReadPrimitiveData(c1) || !ReadPrimitiveData(c2) || !ReadPrimitiveData(c3))
		return false;
	outPrimitive = DMat44(c0, c1, c2, c3);
	return true;
}

MOSS_SUPPRESS_WARNINGS_END

#endif // MOSS_OBJECT_STREAM
