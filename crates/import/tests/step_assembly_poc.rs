//! Isolated proof-of-concept for reading STEP product structure and stated
//! assembly placements. This deliberately does not join STEP metadata to
//! tridi-step tessellated solids or alter the production import result.

#![cfg(feature = "step-assembly-poc")]

use stepq::{
    model::{Graph, Placements, ProductStructure},
    p21::parse,
};

fn file_with(data: &str) -> String {
    format!(
        "ISO-10303-21;HEADER;FILE_SCHEMA(('AP214'));ENDSEC;DATA;{data}ENDSEC;END-ISO-10303-21;"
    )
}

#[test]
fn repeated_usages_remain_distinct_occurrences_of_one_definition() {
    let src = file_with(
        "#10=PRODUCT_DEFINITION('assembly','',$,$);\
         #30=PRODUCT_DEFINITION('part','',$,$);\
         #60=NEXT_ASSEMBLY_USAGE_OCCURRENCE('left','Left pin','',#10,#30,$);\
         #61=NEXT_ASSEMBLY_USAGE_OCCURRENCE('right','Right pin','',#10,#30,$);",
    );
    let graph = Graph::new(parse(src.as_bytes()).expect("valid Part 21 syntax"))
        .expect("all references resolve");
    let structure = ProductStructure::new(&graph);

    assert_eq!(structure.definitions().len(), 2);
    assert_eq!(structure.usages().len(), 2);
    assert_eq!(structure.roots().len(), 1);
    let usages = structure.usages();
    assert_eq!(usages[0].instance, 60);
    assert_eq!(usages[1].instance, 61);
    assert_eq!(usages[0].parent, usages[1].parent);
    assert_eq!(usages[0].child, usages[1].child);
}

#[test]
fn stated_item_defined_transform_is_read_and_occurrence_path_is_retained() {
    // A component placed 10 mm along assembly X and rotated 90 degrees
    // about Z. This is the minimal AP214 placement pattern documented by
    // stepq; its transform maps component millimetres into assembly mm.
    let src = file_with(
        "#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));\
         #2=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNIT_ASSIGNED_CONTEXT((#1)) REPRESENTATION_CONTEXT('',''));\
         #3=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNIT_ASSIGNED_CONTEXT((#1)) REPRESENTATION_CONTEXT('',''));\
         #10=PRODUCT_DEFINITION('assembly','',$,$);\
         #11=PRODUCT_DEFINITION_SHAPE('','',#10);\
         #12=SHAPE_DEFINITION_REPRESENTATION(#11,#13);\
         #13=SHAPE_REPRESENTATION('',(#40),#2);\
         #30=PRODUCT_DEFINITION('part','',$,$);\
         #31=PRODUCT_DEFINITION_SHAPE('','',#30);\
         #32=SHAPE_DEFINITION_REPRESENTATION(#31,#33);\
         #33=SHAPE_REPRESENTATION('',(#50),#3);\
         #40=AXIS2_PLACEMENT_3D('',#41,#42,#43);\
         #41=CARTESIAN_POINT('',(10.,0.,0.));\
         #42=DIRECTION('',(0.,0.,1.));\
         #43=DIRECTION('',(0.,1.,0.));\
         #50=AXIS2_PLACEMENT_3D('',#51,$,$);\
         #51=CARTESIAN_POINT('',(0.,0.,0.));\
         #60=NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','','',#10,#30,$);\
         #61=PRODUCT_DEFINITION_SHAPE('','',#60);\
         #62=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#63,#61);\
         #63=(REPRESENTATION_RELATIONSHIP('','',#33,#13) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#64) SHAPE_REPRESENTATION_RELATIONSHIP());\
         #64=ITEM_DEFINED_TRANSFORMATION('','',#50,#40);",
    );
    let graph = Graph::new(parse(src.as_bytes()).expect("valid Part 21 syntax"))
        .expect("all references resolve");
    let structure = ProductStructure::new(&graph);
    let placements = Placements::new(&graph, &structure);

    let part_transform = placements.usage(0).expect("placement is readable");
    assert_eq!(
        part_transform.apply_point([1.0, 0.0, 0.0]),
        [10.0, 1.0, 0.0]
    );

    let occurrences: Vec<_> = placements.occurrences(structure.roots()[0]).collect();
    assert_eq!(occurrences.len(), 2);
    assert_eq!(occurrences[1].path, [0]);
    assert_eq!(occurrences[1].representation, Some(33));
    assert_eq!(occurrences[1].transform, Ok(part_transform));
}
