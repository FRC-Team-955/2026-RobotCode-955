// https://github.com/Mechanical-Advantage/AdvantageScope/blob/main/src/shared/log/StructDecoder.ts
// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.
/** Class to manage decoding WPILib structs.
 *
 * Specification: https://github.com/wpilibsuite/allwpilib/blob/main/wpiutil/doc/struct.adoc
 */
export class StructDecoder {
    constructor() {
        this.schemaStrings = {};
        this.schemas = {};
    }
    addSchema(name, schema) {
        let schemaStr = typeof schema == "string" ? schema : StructDecoder.textDecoder.decode(schema);
        if (name in this.schemaStrings)
            return;
        this.schemaStrings[name] = schemaStr;
        // Try to compile any missing schemas
        while (true) {
            let compileSuccess = false;
            Object.keys(this.schemaStrings).forEach((schemaName) => {
                if (!(schemaName in this.schemas)) {
                    let success = this.compileSchema(schemaName, this.schemaStrings[schemaName]);
                    compileSuccess = compileSuccess || success;
                }
            });
            if (!compileSuccess) {
                // Nothing was compiled (either everything was already
                // compiled or a schema dependency is missing)
                break;
            }
        }
    }
    compileSchema(name, schema) {
        let valueSchemaStrs = schema
            .trim()
            .split(";")
            .filter((schemaStr) => schemaStr.length > 0);
        let valueSchemas = [];
        for (let i = 0; i < valueSchemaStrs.length; i++) {
            let schemaStr = valueSchemaStrs[i];
            // Get enum data
            let enumData = null;
            if (schemaStr.startsWith("enum")) {
                enumData = {};
                let enumStrStart = schemaStr.indexOf("{") + 1;
                let enumStrEnd = schemaStr.indexOf("}");
                let enumStr = schemaStr
                    .substring(enumStrStart, enumStrEnd)
                    .split("")
                    .filter((char) => char !== " ")
                    .join("");
                enumStr
                    .split(",")
                    .filter((str) => str.length > 0)
                    .forEach((pairStr) => {
                    let pair = pairStr.split("=");
                    if (pair.length === 2 && !isNaN(Number(pair[1]))) {
                        enumData[Number(pair[1])] = pair[0];
                    }
                });
                schemaStr = schemaStr.substring(enumStrEnd + 1);
            }
            // Remove type from schema string
            let schemaStrSplit = schemaStr.split(" ").filter((str) => str.length > 0);
            let type = schemaStrSplit.shift();
            if (!VALID_TYPE_STRINGS.includes(type) && !(type in this.schemas)) {
                // Missing struct, can't finish compiling
                return false;
            }
            let nameStr = schemaStrSplit.join("");
            // Get name and (bit length or array)
            let name;
            let bitfieldWidth = null;
            let arrayLength = null;
            if (nameStr.includes(":")) {
                // Bitfield
                let split = nameStr.split(":");
                name = split[0];
                bitfieldWidth = Number(split[1]);
                // Check for invalid bitfield
                if (!BITFIELD_VALID_TYPES.includes(type))
                    continue;
                if (type === ValueType.Bool && bitfieldWidth !== 1)
                    continue;
            }
            else if (nameStr.includes("[")) {
                // Array
                let split = nameStr.split("[");
                name = split[0];
                arrayLength = Number(split[1].split("]")[0]);
            }
            else {
                // Normal value
                name = nameStr;
            }
            // Create schema
            valueSchemas.push({
                name: name,
                type: type,
                enum: enumData,
                bitfieldWidth: bitfieldWidth,
                arrayLength: arrayLength,
                bitRange: [0, 0]
            });
        }
        // Find bit positions
        let bitPosition = 0;
        let bitfieldPosition = null;
        let bitfieldLength = null;
        for (let i = 0; i < valueSchemas.length; i++) {
            let valueSchema = valueSchemas[i];
            if (!VALID_TYPE_STRINGS.includes(valueSchema.type)) {
                // Referencing another struct
                if (bitfieldPosition !== null || bitfieldLength !== null) {
                    bitPosition += bitfieldLength - bitfieldPosition;
                }
                bitfieldPosition = null;
                bitfieldLength = null;
                let length = this.schemas[valueSchema.type].length;
                if (valueSchema.arrayLength !== null) {
                    length *= valueSchema.arrayLength;
                }
                valueSchema.bitRange = [bitPosition, bitPosition + length];
                bitPosition += length;
            }
            else if (valueSchema.bitfieldWidth === null) {
                // Normal or array value
                if (bitfieldPosition !== null || bitfieldLength !== null) {
                    bitPosition += bitfieldLength - bitfieldPosition;
                }
                bitfieldPosition = null;
                bitfieldLength = null;
                let bitLength = VALUE_TYPE_MAX_BITS.get(valueSchema.type);
                if (valueSchema.arrayLength !== null) {
                    bitLength *= valueSchema.arrayLength;
                }
                valueSchema.bitRange = [bitPosition, bitPosition + bitLength];
                bitPosition += bitLength;
            }
            else {
                // Bitfield value
                let typeLength = VALUE_TYPE_MAX_BITS.get(valueSchema.type);
                let valueBitLength = Math.min(valueSchema.bitfieldWidth, typeLength);
                if (bitfieldPosition === null || // No bitfield started
                    bitfieldLength === null || // No bitfield started
                    (valueSchema.type !== ValueType.Bool && bitfieldLength !== typeLength) || // Current bitfield is a different size (except for boolean that fits anywhere)
                    bitfieldPosition + valueBitLength > bitfieldLength // Current bitfield won't fit this data
                ) {
                    // Start new bitfield
                    if (bitfieldPosition !== null || bitfieldLength !== null) {
                        bitPosition += bitfieldLength - bitfieldPosition;
                    }
                    bitfieldPosition = 0;
                    bitfieldLength = typeLength;
                }
                valueSchema.bitRange = [bitPosition, bitPosition + valueBitLength];
                bitfieldPosition += valueBitLength;
                bitPosition += valueBitLength;
            }
        }
        if (bitfieldPosition !== null || bitfieldLength !== null) {
            bitPosition += bitfieldLength - bitfieldPosition;
        }
        // Save schema
        this.schemas[name] = {
            length: bitPosition,
            valueSchemas: valueSchemas
        };
        return true;
    }
    /** Converts struct-encoded data with a known schema to an object. */
    decode(name, value, bitLength) {
        if (!(name in this.schemas)) {
            throw new Error("Schema not defined");
        }
        if (bitLength === undefined)
            bitLength = value.length * 8;
        let outputData = {};
        let outputSchemaTypes = {};
        let schema = this.schemas[name];
        for (let i = 0; i < schema.valueSchemas.length; i++) {
            let valueSchema = schema.valueSchemas[i];
            const [valueArray, valueBitLength] = StructDecoder.sliceBits(value, valueSchema.bitRange);
            if (VALID_TYPE_STRINGS.includes(valueSchema.type)) {
                let type = valueSchema.type;
                if (valueSchema.arrayLength === null) {
                    // Normal type
                    outputData[valueSchema.name] = StructDecoder.decodeValue(valueArray, type, valueSchema.enum);
                }
                else {
                    // Array type
                    let value = [];
                    let itemLength = (valueSchema.bitRange[1] - valueSchema.bitRange[0]) / valueSchema.arrayLength;
                    for (let position = 0; position < valueBitLength; position += itemLength) {
                        value.push(StructDecoder.decodeValue(StructDecoder.sliceBits(valueArray, [position, position + itemLength])[0], type, valueSchema.enum));
                    }
                    if (type === ValueType.Char) {
                        outputData[valueSchema.name] = value.join("");
                    }
                    else {
                        outputData[valueSchema.name] = value;
                    }
                }
            }
            else {
                // Child struct
                let isArray = valueSchema.arrayLength !== null;
                outputSchemaTypes[valueSchema.name] = valueSchema.type + (isArray ? "[]" : "");
                let child = isArray
                    ? this.decodeArray(valueSchema.type, valueArray, valueSchema.arrayLength)
                    : this.decode(valueSchema.type, valueArray, valueBitLength);
                outputData[valueSchema.name] = child.data;
                Object.keys(child.schemaTypes).forEach((field) => {
                    outputSchemaTypes[valueSchema.name + "/" + field] = child.schemaTypes[field];
                });
            }
        }
        return {
            data: outputData,
            schemaTypes: outputSchemaTypes
        };
    }
    /** Converts struct-encoded data with a known array schema to an object. */
    decodeArray(name, value, arrayLength) {
        if (!(name in this.schemas)) {
            throw new Error("Schema not defined");
        }
        let outputData = [];
        let outputSchemaTypes = {};
        let schemaLength = this.schemas[name].length / 8;
        let length = arrayLength === undefined ? value.length / schemaLength : arrayLength;
        for (let i = 0; i < length; i++) {
            let decodedData = this.decode(name, value.slice(i * schemaLength, (i + 1) * schemaLength));
            outputData.push(decodedData.data);
            Object.entries(decodedData.schemaTypes).forEach(([itemKey, itemSchemaType]) => {
                outputSchemaTypes[i.toString() + "/" + itemKey] = itemSchemaType;
            });
            outputSchemaTypes[i.toString()] = name;
        }
        return {
            data: outputData,
            schemaTypes: outputSchemaTypes
        };
    }
    /** Decode a uint8 array as a single value based on the known type. */
    static decodeValue(value, type, enumData) {
        let paddedValue = new Uint8Array(VALUE_TYPE_MAX_BITS.get(type) / 8);
        paddedValue.set(value);
        let dataView = new DataView(paddedValue.buffer);
        let output;
        switch (type) {
            case ValueType.Bool:
                output = dataView.getUint8(0) > 0;
                break;
            case ValueType.Char:
                output = this.textDecoder.decode(value);
                break;
            case ValueType.Int8:
                output = dataView.getInt8(0);
                break;
            case ValueType.Int16:
                output = dataView.getInt16(0, true);
                break;
            case ValueType.Int32:
                output = dataView.getInt32(0, true);
                break;
            case ValueType.Int64:
                // JS doesn't support int64, get as close as possible
                output = Number(dataView.getBigInt64(0, true));
                break;
            case ValueType.Uint8:
                output = dataView.getUint8(0);
                break;
            case ValueType.Uint16:
                output = dataView.getUint16(0, true);
                break;
            case ValueType.Uint32:
                output = dataView.getUint32(0, true);
                break;
            case ValueType.Uint64:
                // JS doesn't support uint64, get as close as possible
                output = Number(dataView.getBigUint64(0, true));
                break;
            case ValueType.Float:
            case ValueType.Float32:
                output = dataView.getFloat32(0, true);
                break;
            case ValueType.Double:
            case ValueType.Float64:
                output = dataView.getFloat64(0, true);
                break;
        }
        if (enumData !== null && output in enumData) {
            output = enumData[output];
        }
        return output;
    }
    static sliceBits(input, range) {
        if (range[0] % 8 == 0 && range[1] % 8 === 0) {
            return [input.slice(range[0] / 8, range[1] / 8), range[1] - range[0]];
        }
        else {
            return [this.toUint8Array(this.toBoolArray(input).slice(range[0], range[1])), range[1] - range[0]];
        }
    }
    /** Convert a uint8 array to an array of booleans for each bit. */
    static toBoolArray(values) {
        let output = [];
        values.forEach((value) => {
            for (let shift = 0; shift < 8; shift++) {
                output.push(((1 << shift) & value) > 0);
            }
        });
        return output;
    }
    /** Convert an array of booleans to a uint8 array. */
    static toUint8Array(values) {
        let array = new Uint8Array(Math.ceil(values.length / 8));
        for (let i = 0; i < values.length; i++) {
            if (values[i]) {
                let byte = Math.floor(i / 8);
                let bit = i % 8;
                array[byte] |= 1 << bit;
            }
        }
        return array;
    }
    /** Returns a serialized version of the data from this decoder. */
    toSerialized() {
        return {
            schemaStrings: this.schemaStrings,
            schemas: this.schemas
        };
    }
    /** Creates a new decoder based on the data from `toSerialized()` */
    static fromSerialized(serializedData) {
        let decoder = new StructDecoder();
        decoder.schemaStrings = serializedData.schemaStrings;
        decoder.schemas = serializedData.schemas;
        return decoder;
    }
}
StructDecoder.textDecoder = new TextDecoder();
export default StructDecoder;
var ValueType;
(function (ValueType) {
    ValueType["Bool"] = "bool";
    ValueType["Char"] = "char";
    ValueType["Int8"] = "int8";
    ValueType["Int16"] = "int16";
    ValueType["Int32"] = "int32";
    ValueType["Int64"] = "int64";
    ValueType["Uint8"] = "uint8";
    ValueType["Uint16"] = "uint16";
    ValueType["Uint32"] = "uint32";
    ValueType["Uint64"] = "uint64";
    ValueType["Float"] = "float";
    ValueType["Float32"] = "float32";
    ValueType["Double"] = "double";
    ValueType["Float64"] = "float64";
})(ValueType || (ValueType = {}));
const VALID_TYPE_STRINGS = Object.values(ValueType);
const BITFIELD_VALID_TYPES = [
    ValueType.Bool,
    ValueType.Int8,
    ValueType.Int16,
    ValueType.Int32,
    ValueType.Int64,
    ValueType.Uint8,
    ValueType.Uint16,
    ValueType.Uint32,
    ValueType.Uint64
];
const VALUE_TYPE_MAX_BITS = new Map([
    [ValueType.Bool, 8],
    [ValueType.Char, 8],
    [ValueType.Int8, 8],
    [ValueType.Int16, 16],
    [ValueType.Int32, 32],
    [ValueType.Int64, 64],
    [ValueType.Uint8, 8],
    [ValueType.Uint16, 16],
    [ValueType.Uint32, 32],
    [ValueType.Uint64, 64],
    [ValueType.Float, 32],
    [ValueType.Float32, 32],
    [ValueType.Double, 64],
    [ValueType.Float64, 64]
]);
