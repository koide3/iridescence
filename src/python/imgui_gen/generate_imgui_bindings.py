"""Generate the pybind11 bindings of Dear ImGui (pyridescence.imgui_gen) with litgen.

Usage (from the repository root):
    pip install litgen
    python src/python/imgui_gen/generate_imgui_bindings.py

Rewrites the code between the litgen markers in src/python/imgui_gen/pybind_imgui_gen.cpp
and src/python/pyridescence/imgui_gen.pyi. The legacy hand-written module (pyridescence.imgui) is not touched.
The options are adapted from imgui_bundle (https://github.com/pthom/imgui_bundle, MIT) for pybind11 and imgui 1.89.
"""
import re, sys
import litgen
from litgen.options import LitgenOptions
from litgen.internal import cpp_to_python
from codemanip import code_utils
from codemanip.code_replacements import RegexReplacementList
from codemanip.code_utils import join_string_by_pipe_char


def preprocess(code: str) -> str:
    code = re.sub(r"IM_FMTARGS\(\d\)", "", code)
    code = re.sub(r"IM_FMTLIST\(\d\)", "", code)
    code = re.sub(r"^(\s+IM_VEC[24]_CLASS_EXTRA)(\s)", r"\1;\2", code, flags=re.MULTILINE)
    return code


def make_options() -> LitgenOptions:
    o = LitgenOptions()  # pybind11 by default
    o.cpp_indent_size = 2
    o.namespaces_root = ["ImGui"]
    o.python_max_line_length = -1
    o.python_convert_to_snake_case = True
    o.original_location_flag_show = False
    o.original_signature_flag_show = True
    o.python_run_black_formatter = True
    o.python_black_formatter_line_length = 120

    so = o.srcmlcpp_options
    so.functions_api_prefixes = "IMGUI_API"
    so.header_filter_acceptable__regex = code_utils.append_regex(so.header_filter_acceptable__regex, "^IMGUI_DISABLE$|^IMGUI_HAS_DOCK$")
    so.code_preprocess_function = preprocess
    so.flag_show_progress = False
    o.fn_exclude_non_api = False

    # naming
    o.type_replacements = cpp_to_python.standard_type_replacements()
    o.type_replacements.merge_replacements(RegexReplacementList.from_string(r"""
        ^signed char$ -> int
        ^char$ -> int
        \bImVector\s*<\s*(.*?)\s*> -> ImVector_\1
    """))
    o.type_replacements.add_last_replacement(r"ImGui([A-Z][a-zA-Z0-9]*)", r"\1")
    o.var_names_replacements.add_last_replacement(r"^id$", "id_")
    o.var_names_replacements.add_last_replacement(r"im_gui_", "")
    o.var_names_replacements.add_last_replacement(r"^_([xyzw])$", r"\1")  # ImVec2(_x, _y) -> ImVec2(x, y), as the legacy API
    o.enum_flag_remove_values_prefix = True
    o.enum_flag_remove_values_prefix_group_private = True
    o.enum_make_arithmetic__regex = r".*"
    o.enum_make_flag__regex = r".*"

    # exclusions
    o.fn_exclude_by_name__regex = join_string_by_pipe_char([
        r"\bGetAllocatorFunctions\b", r"\bSetAllocatorFunctions\b", r"\bMemAlloc\b", r"\bMemFree\b",
        r"\bGetTexDataAsAlpha8\b", r"\bGetTexDataAsRGBA32\b", r"\bCalcTextSizeA\b", "appendfv",
        r"^GetGlyphRange", r"^SetDragDropPayload$", r"^AcceptDragDropPayload$", r"^GetDragDropPayload$",
        r"^GetKeyChordName$", r"^InputText",  # char* buffers -> handled by custom code / imgui_stdlib
        # The context is owned by the viewer (guik::LightViewer); ImGuiContext is also not copyable for pybind11
        r"^CreateContext$", r"^DestroyContext$", r"^GetCurrentContext$", r"^SetCurrentContext$",
    ])
    o.member_exclude_by_name__regex = join_string_by_pipe_char([r"^TexPixelsAlpha8$", r"^Stb$", r"^CmdLists$"])
    o.member_exclude_by_type__regex = join_string_by_pipe_char([
        r"^ImDrawCallback$", r"const ImWchar\s*\*", r"unsigned char\s*\*", r"unsigned int\s*\*", r"ImGuiStoragePair",
    ])
    o.member_readonly_by_type__regex = r"^char\s*\*"

    # adaptations
    def is_immutable(t: str) -> bool:
        return t in ["ImGuiDataType_", "ImGuiKey", "ImGuiID", "ImS8", "ImU8", "ImS16", "ImU16", "ImS32", "ImU32", "ImS64", "ImU64"] or t.endswith("Flags")
    o.fn_params_adapt_mutable_param_with_default_value__fn_is_known_immutable_type = is_immutable
    o.class_copy__regex = r"^ImVec2$|^ImVec4$|^ImColor$"
    o.member_numeric_c_array_types += "|ImGuiID|ImS8|ImU8|ImS16|ImU16|ImS32|ImU32|ImS64|ImU64"
    o.fn_force_overload__regex = join_string_by_pipe_char([
        r"^SetScroll", r"^Drag", r"^Slider", r"Popup", r"DrawList", r"^Table", r"^SetWindowPos", r"^SetWindowSize",
        r"^SetWindowCollapsed", r"^ImageButton$", r"^IsKey", r"^IsMouse", r"^ColorPicker", r"^ColorEdit", r"^GetIO",
    ])
    o.fn_return_force_policy_reference_for_pointers__regex = r".*"
    o.fn_return_force_policy_reference_for_references__regex = r".*"
    o.fn_params_replace_buffer_by_array__regex = r"^Plot"
    o.fn_params_exclude_types__regex = r"size_t[ ]*\*"
    o.fn_exclude_by_param_type__regex = r"^char$|^const ImWchar \*$|^ImGuiErrorLogCallback$|\* \*|^va_list$"
    o.fn_params_output_modifiable_immutable_to_return__regex = r".*"
    o.fn_params_replace_c_array_modifiable_by_boxed__regex = ""

    # ImVector<T>
    types = ["int", "uint", "float", "char", "ImDrawIdx", "ImDrawCmd", "ImDrawChannel", "ImDrawVert", "ImVec4", "ImVec2",
             "ImFontGlyph", "ImGuiPlatformMonitor", "ImFontConfig"]
    # Only a minimal ImVector API (len / indexing / iteration / push_back) is published
    o.member_exclude_by_name_and_class__regex = {
        # operator[] has no bounds check (an assert only): bounds-checked __getitem__ / __setitem__ are custom bindings
        "ImVec2": r"^operator\[\]$", "ImVec4": r"^operator\[\]$",
        "ImVector": join_string_by_pipe_char([
        r"^Size$", r"^Capacity$", r"^Data$", r"^clear_delete$", r"^size_in_bytes$", r"^max_size$", r"^capacity$",
        r"^begin$", r"^end$", r"^front$", r"^back$", r"^swap$", r"^_grow_capacity$", r"^resize$", r"^shrink$",
        r"^reserve$", r"^reserve_discard$", r"^erase$", r"^erase_unsorted$", r"^insert$", r"^contains$",
        r"^find$", r"^find_index$", r"^find_erase$", r"^find_erase_unsorted$", r"^index_from_ptr$"])}
    o.class_template_options.add_specialization(
        name_regex="^ImVector$", cpp_types_list_str=types,
        cpp_synonyms_list_str=["ImTextureID=int", "ImGuiID=uint", "ImU32=uint", "ImWchar32=uint",
                               "ImWchar=ImWchar32", "ImU8=uchar"])
    o.postprocess_pydef_function = postprocess_pydef
    add_custom_bindings(o)
    return o


def postprocess_pydef(code: str) -> str:
    # ImVec2 / ImVec4 expose the buffer protocol (np.asarray(v)), as the hand-written classes did
    for name in ["ImVec2", "ImVec4"]:
        code, n = re.subn(r'py::class_<%s>\s*\(m, "%s", ' % (name, name), 'py::class_<%s>(m, "%s", py::buffer_protocol(), ' % (name, name), code)
        assert n == 1, name
    return code


VEC_PYDEF = """
    LG_CLASS.def(py::init([](py::array_t<float, py::array::c_style | py::array::forcecast> a) {
        if (a.size() != @N@) throw py::value_error("expected @N@ values");
        auto v = std::make_unique<LG_CPP_CLASS_NAME>(); std::copy(a.data(), a.data() + @N@, &v->x); return v; }), py::arg("@ARG@"));
    LG_CLASS.def_buffer([](LG_CPP_CLASS_NAME& v) { return py::buffer_info(&v.x, sizeof(float), py::format_descriptor<float>::format(), 1, {@N@}, {sizeof(float)}); });
    LG_CLASS.def("__len__", [](const LG_CPP_CLASS_NAME&) { return @N@; });
    LG_CLASS.def("__getitem__", [](const LG_CPP_CLASS_NAME& v, int i) { if (i < 0) i += @N@; if (i < 0 || i >= @N@) throw py::index_error(); return (&v.x)[i]; });
    LG_CLASS.def("__setitem__", [](LG_CPP_CLASS_NAME& v, int i, float x) { if (i < 0) i += @N@; if (i < 0 || i >= @N@) throw py::index_error(); (&v.x)[i] = x; });
    LG_CLASS.def("__repr__", [](const LG_CPP_CLASS_NAME& v) { std::string s = "LG_CPP_CLASS_NAME("; for (int i = 0; i < @N@; i++) s += (i ? ", " : "") + std::to_string((&v.x)[i]); return s + ")"; });
    py::implicitly_convertible<py::tuple, LG_CPP_CLASS_NAME>();
    py::implicitly_convertible<py::list, LG_CPP_CLASS_NAME>();
    py::implicitly_convertible<py::array, LG_CPP_CLASS_NAME>();
"""

VEC_STUB = """
    def __init__(self, @ARG@: np.ndarray | Tuple[float, ...] | List[float]) -> None: ...
    def __len__(self) -> int: ...
    def __getitem__(self, i: int) -> float: ...
    def __setitem__(self, i: int, value: float) -> None: ...
"""


def add_custom_bindings(o: LitgenOptions) -> None:
    for name, n, arg in [("ImVec2", 2, "xy"), ("ImVec4", 4, "xyzw")]:  # same keyword names as the legacy API
        o.custom_bindings.add_custom_bindings_to_class(qualified_class=name, pydef_code=VEC_PYDEF.replace("@N@", str(n)).replace("@ARG@", arg), stub_code=VEC_STUB.replace("@ARG@", arg))

    # ImTextureID is void*: take a glk.Texture or an OpenGL texture name instead
    o.fn_exclude_by_name__regex = code_utils.append_regex(o.fn_exclude_by_name__regex, r"^Image$|^ImageButton$")
    o.custom_bindings.add_custom_bindings_to_main_module(
        stub_code="""
        def image(texture: glk.Texture | int, size: ImVec2, uv0: ImVec2 = ImVec2(0, 0), uv1: ImVec2 = ImVec2(1, 1), tint_col: ImVec4 = ImVec4(1, 1, 1, 1), border_col: ImVec4 = ImVec4(0, 0, 0, 0)) -> None:
            \"\"\"Draw a texture (glk.Texture or OpenGL texture name)\"\"\"
            ...
        def image_button(str_id: str, texture: glk.Texture | int, size: ImVec2, uv0: ImVec2 = ImVec2(0, 0), uv1: ImVec2 = ImVec2(1, 1), bg_col: ImVec4 = ImVec4(0, 0, 0, 0), tint_col: ImVec4 = ImVec4(1, 1, 1, 1)) -> bool: ...
        """,
        pydef_code="""
        auto to_tex_id = [](py::handle tex) -> ImTextureID {
            if (py::isinstance<glk::Texture>(tex)) return reinterpret_cast<ImTextureID>(static_cast<std::uintptr_t>(tex.cast<glk::Texture&>().id()));
            return reinterpret_cast<ImTextureID>(tex.cast<std::uintptr_t>());
        };
        LG_MODULE.def("image", [to_tex_id](py::handle tex, const ImVec2& size, const ImVec2& uv0, const ImVec2& uv1, const ImVec4& tint_col, const ImVec4& border_col) {
            ImGui::Image(to_tex_id(tex), size, uv0, uv1, tint_col, border_col); },
            py::arg("texture"), py::arg("size"), py::arg("uv0") = ImVec2(0, 0), py::arg("uv1") = ImVec2(1, 1), py::arg("tint_col") = ImVec4(1, 1, 1, 1), py::arg("border_col") = ImVec4(0, 0, 0, 0));
        LG_MODULE.def("image_button", [to_tex_id](const char* str_id, py::handle tex, const ImVec2& size, const ImVec2& uv0, const ImVec2& uv1, const ImVec4& bg_col, const ImVec4& tint_col) {
            return ImGui::ImageButton(str_id, to_tex_id(tex), size, uv0, uv1, bg_col, tint_col); },
            py::arg("str_id"), py::arg("texture"), py::arg("size"), py::arg("uv0") = ImVec2(0, 0), py::arg("uv1") = ImVec2(1, 1), py::arg("bg_col") = ImVec4(0, 0, 0, 0), py::arg("tint_col") = ImVec4(1, 1, 1, 1));
        """,
    )


def make_stdlib_options() -> LitgenOptions:
    """imgui_stdlib.h: InputText* with std::string, returned as (changed, text)"""
    o = make_options()
    o.custom_bindings = type(o.custom_bindings)()  # do not emit the custom bindings twice
    o.fn_exclude_by_name__regex = ""
    # C callbacks cannot come from Python: drop them (they have default values)
    o.fn_params_exclude_types__regex = r"^ImGuiInputTextCallback$|^void \*$"
    return o


if __name__ == "__main__":
    import os
    root = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../.."))
    imgui_dir = root + "/thirdparty/imgui"
    out_cpp = root + "/src/python/imgui_gen/pybind_imgui_gen.cpp"
    out_pyi = root + "/src/python/pyridescence/imgui_gen.pyi"
    g = litgen.LitgenGenerator(make_options())
    g.process_cpp_file(imgui_dir + "/imgui.h")
    g.lg_context.options = make_stdlib_options()
    g.process_cpp_file(imgui_dir + "/misc/cpp/imgui_stdlib.h")
    g.write_generated_code(output_cpp_pydef_file=out_cpp, output_stub_pyi_file=out_pyi)
