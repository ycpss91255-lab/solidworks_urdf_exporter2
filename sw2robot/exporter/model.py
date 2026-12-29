"""Extract a link/joint model from a SolidWorks assembly document.

Policy: one top-level component = one URDF link.  The link tree is a spanning
tree over the mate-connectivity graph rooted at a base component.

Joint type per tree edge is inferred from the mates connecting the two links:
a **CONCENTRIC** mate (shared cylinder axis) makes the edge **revolute** about
that axis; otherwise the edge is **fixed**.  (This family of assemblies is fully
constrained -- closed loops -- so ``GetRemainingDOFs`` yields no movable DOF;
the concentric-axis heuristic recovers the intended hinges.)

Frames: each link gets an *anchor* frame.  Revolute links anchor a world-aligned
frame on the rotation axis (so the URDF joint rotates the part about the real
hinge line); other links anchor their own component frame.  The mesh is placed
back with the link's ``<visual>`` origin.
"""

from __future__ import annotations

from .fastener_words import _load_word_patterns, _word_pattern
from .mate_relation import (
    _STRICT_MIN_RADIUS,
    classify_edge_auto,
    classify_edge_geo,
    mate_motion_basis,
    strict_min_radius,
)
from .modelparts.assemble import AllLinksExcludedError as AllLinksExcludedError
from .modelparts.assemble import actuator_names, build_model, from_graph
from .modelparts.assemble import graph_with_joint_settings as graph_with_joint_settings
from .modelparts.assemble import weld_configured_fasteners as weld_configured_fasteners
from .modelparts.com_document import (
    _active_configuration_name as _active_configuration_name,
)
from .modelparts.com_document import (
    _component_states,
    _mate_edges,
    _snap_unsolved_mates,
    capture_deep_worlds,
    extract_other_configurations,
    extract_part_graph,
    extract_reference_axes,
    extract_reference_geometry,
    extract_subgraphs,
    extract_sw2urdf_attribute,
    origin_mates,
    resolve_sw2urdf_pids,
    to_graph_state,
)
from .modelparts.com_document import (
    _coordinate_system_state as _coordinate_system_state,
)
from .modelparts.com_document import _reference_axis_state as _reference_axis_state
from .modelparts.com_document import (
    extract_part_reference_geometry as extract_part_reference_geometry,
)
from .modelparts.com_parts import (
    DOF_FOLDER_NAME,
    _apply_dof_filter,
    _com_int,
    _coordsys_owner_component,
    _document_features,
    _frame_link_name,
    _limit_distance_travel,
    _snap_limit_noise,
    _warn_unsolved_mates,
    build_mate_graph,
    coordinate_system_ports,
    extract_components,
    extract_coordinate_systems,
    extract_graph,
    extract_limit_joints,
    read_dof_edges,
)
from .modelparts.com_parts import MateAdjacency as MateAdjacency
from .modelparts.com_parts import _angle_between_directions as _angle_between_directions
from .modelparts.com_parts import _angle_mate_rows as _angle_mate_rows
from .modelparts.com_parts import _assembly_mate_rows as _assembly_mate_rows
from .modelparts.com_parts import _assembly_mates_for_state as _assembly_mates_for_state
from .modelparts.com_parts import _limit_mate_values as _limit_mate_values
from .modelparts.com_parts import _material_values_set as _material_values_set
from .modelparts.com_parts import _record_cad_source as _record_cad_source
from .modelparts.com_parts import (
    component_appearance_color as component_appearance_color,
)
from .modelparts.config_tree import (
    _config_parent_map,
    _negated_mimic,
    _up_axis_matrix,
    build_tree,
)
from .modelparts.config_tree import _config_root_anchor as _config_root_anchor
from .modelparts.config_tree import _root_anchor_at as _root_anchor_at
from .modelparts.config_tree import _root_axis_mapping as _root_axis_mapping
from .modelparts.expand import _attach_assembly_limit as _attach_assembly_limit
from .modelparts.expand import (
    _attach_assembly_tree_edges as _attach_assembly_tree_edges,
)
from .modelparts.expand import _rebase_assembly_travel as _rebase_assembly_travel
from .modelparts.expand import _subgraph_is_movable, observed_turning_pairs
from .modelparts.hardware import (
    _FASTENER_WORD,
    _MOTION_SCREW,
    UNDRIVEN,
    _on_line,
    _transmission_lines,
    is_actuator_part,
    is_fastener_part,
    keep_actuated_joints,
    review_joint_drives,
)
from .modelparts.limits import _contact_point_on_axis
from .modelparts.loops import (
    CLOSURE_ROOT_LINK,
    _parent_chain,
    loop_closure_link_keys,
    loop_closure_link_name,
    resolve_mimic_masters,
)
from .modelparts.mass import _read_part_props, _sw_mass_overridden, _sw_mass_props
from .modelparts.records import _SCOPED_FRAME_REF as _SCOPED_FRAME_REF
from .modelparts.records import (
    Component,
    Joint,
    Port,
    RobotModel,
    _edge_rec,
    _frame_bodiless,
    _lock_record,
    _note_legacy_link,
    is_bodiless,
    legacy_link_aliases,
    make_component,
    safe_name,
    unique_name,
)
from .modelparts.records import _resolve_cad_axis as _resolve_cad_axis
from .modelparts.records import _resolve_cad_datum as _resolve_cad_datum
from .modelparts.records import _subassembly_instances as _subassembly_instances
from .modelparts.records import cad_frame_groups as cad_frame_groups
from .modelparts.records import config_frame_links as config_frame_links
from .modelparts.records import model_reference_axes as model_reference_axes
from .modelparts.records import occurrence_color as occurrence_color
from .modelparts.records import resolve_cad_frame as resolve_cad_frame
from .modelparts.solver import (
    _GLOBAL_SOLVE_MAX_BODIES,
    _LOCK_PROBE_MAX_COST,
    _blocks,
    _lock_probe_residual,
    _lock_probe_rigid_bodies,
    _mirror_axis_fallback,
    apply_reference_axis_overrides,
)
from .modelparts.solver import _datum_is_rigid as _datum_is_rigid
from .modelparts.solver import _restrict_joint_motion as _restrict_joint_motion
from .modelparts.sw2urdf import _excluded, _joint_type_summary
from .modelparts.tree import (
    _auto_parent_map,
    _bind_expanded,
    choose_base,
    physics_from_cfg,
    resolve_directed,
    resolve_ports,
)
from .name_index import cad_part_names
from .swcom import as_iface

__all__ = [
    "CLOSURE_ROOT_LINK",
    "DOF_FOLDER_NAME",
    "UNDRIVEN",
    "_FASTENER_WORD",
    "_GLOBAL_SOLVE_MAX_BODIES",
    "_LOCK_PROBE_MAX_COST",
    "_MOTION_SCREW",
    "_STRICT_MIN_RADIUS",
    "Component",
    "Joint",
    "Port",
    "RobotModel",
    "_apply_dof_filter",
    "_auto_parent_map",
    "_bind_expanded",
    "_blocks",
    "_com_int",
    "_component_states",
    "_config_parent_map",
    "_contact_point_on_axis",
    "_coordsys_owner_component",
    "_document_features",
    "_edge_rec",
    "_excluded",
    "_frame_bodiless",
    "_frame_link_name",
    "_joint_type_summary",
    "_limit_distance_travel",
    "_load_word_patterns",
    "_lock_probe_residual",
    "_lock_probe_rigid_bodies",
    "_lock_record",
    "_mate_edges",
    "_mirror_axis_fallback",
    "_negated_mimic",
    "_note_legacy_link",
    "_on_line",
    "_parent_chain",
    "_read_part_props",
    "_snap_limit_noise",
    "_snap_unsolved_mates",
    "_subgraph_is_movable",
    "_sw_mass_overridden",
    "_sw_mass_props",
    "_transmission_lines",
    "_up_axis_matrix",
    "_warn_unsolved_mates",
    "_word_pattern",
    "actuator_names",
    "apply_reference_axis_overrides",
    "as_iface",
    "build_mate_graph",
    "build_model",
    "build_tree",
    "cad_part_names",
    "capture_deep_worlds",
    "choose_base",
    "classify_edge_auto",
    "classify_edge_geo",
    "coordinate_system_ports",
    "extract_components",
    "extract_coordinate_systems",
    "extract_graph",
    "extract_limit_joints",
    "extract_other_configurations",
    "extract_part_graph",
    "extract_reference_axes",
    "extract_reference_geometry",
    "extract_subgraphs",
    "extract_sw2urdf_attribute",
    "from_graph",
    "is_actuator_part",
    "is_bodiless",
    "is_fastener_part",
    "keep_actuated_joints",
    "legacy_link_aliases",
    "loop_closure_link_keys",
    "loop_closure_link_name",
    "make_component",
    "mate_motion_basis",
    "observed_turning_pairs",
    "origin_mates",
    "physics_from_cfg",
    "read_dof_edges",
    "resolve_directed",
    "resolve_mimic_masters",
    "resolve_ports",
    "resolve_sw2urdf_pids",
    "review_joint_drives",
    "safe_name",
    "strict_min_radius",
    "to_graph_state",
    "unique_name",
]


def __getattr__(name):
    # Names rebound at run time are read from the module that rebinds them,
    # so a reader here sees the current value, not a copy made at import.
    if name == "_DOF_ACTIVE":
        from .modelparts import com_parts
        return com_parts._DOF_ACTIVE
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
































