"""Package an exported 640×320 YOLO11n-seg ONNX for the vehicle's sparse mask queries."""

import argparse
import json
from pathlib import Path

import onnx
from onnx import TensorProto, helper, shape_inference


HEAD = "/network/model.23/Concat_6_output_0"
PROTOTYPES = "/network/model.23/proto/cv3/act/Mul_output_0"
CLASSES = ["con", "truck", "sedan", "traffic_light"]


def export(source, output, precision):
    model = shape_inference.infer_shapes(onnx.load(source))
    metadata = {entry.key: entry.value for entry in model.metadata_props}
    if json.loads(metadata["classes"]) != CLASSES:
        raise ValueError("Unexpected segmentation class order")
    packed = onnx.utils.Extractor(model).extract_model(["images"], [HEAD, PROTOTYPES])
    graph = packed.graph
    network_precision = "int8" if any(node.op_type == "QuantizeLinear" for node in graph.node) else (
        "fp16" if graph.output[0].type.tensor_type.elem_type == TensorProto.FLOAT16 else "fp32"
    )
    if network_precision != precision:
        raise ValueError(f"Source network is {network_precision}, expected {precision}")

    for source_tensor, name, count in ((HEAD, "predictions", 40 * 4200),
                                       (PROTOTYPES, "prototypes", 32 * 80 * 160)):
        shape = helper.make_tensor(f"{name}_packed_shape", TensorProto.INT64, [3], [1, 1, count])
        graph.initializer.append(shape)
        graph.node.extend([
            helper.make_node("Cast", [source_tensor], [f"{name}_half"], to=TensorProto.FLOAT16),
            helper.make_node("Reshape", [f"{name}_half", shape.name], [f"{name}_flat"]),
        ])
    graph.node.append(helper.make_node("Concat", ["predictions_flat", "prototypes_flat"], ["packed"], axis=2))
    del graph.output[:]
    graph.output.append(helper.make_tensor_value_info("packed", TensorProto.FLOAT16, [1, 1, 577600]))
    helper.set_model_props(packed, {
        "classes": json.dumps(CLASSES),
        "input": "RGB NCHW float32 [1,3,320,640], range [0,1]; centered letterbox, pad 114",
        "compute_precision": precision,
        "outputs": "FP16 packed [1,1,577600], predictions [40,4200] then prototypes [32,80,160]",
    })
    onnx.checker.check_model(packed, full_check=True)
    onnx.save(packed, output)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--precision", required=True, choices=("fp32", "fp16", "int8"))
    args = parser.parse_args()
    export(args.source, args.output, args.precision)
