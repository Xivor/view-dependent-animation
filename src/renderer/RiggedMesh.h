#pragma once
#include "renderer/Mesh.h"
#include "renderer/AnimatedMesh.h"
#include "renderer/RenderPipeline.h"
#include "renderer/Deformation.h"


// TODO this class and AnimatedMesh have some DISGUSTING code duplication. This ends up as technical debt for solving later.
// NOTE throughout the code for this class, the words "joint" and "bone" come up, but they actually mean the same thing
// BUG there seems to have some kind of mismatch between the input files, so the mesh ends up not rendering well
class RiggedMesh : public Mesh {
  public:
    explicit RiggedMesh(const std::string& objPath, const std::string& jointsPath, const std::string& weightsPath, const std::string& posePath);
    ~RiggedMesh() override;
    void uploadUniforms(const Shader& shader, const RenderContext& ctx) const override;
    void calculateJointsGlobalTransforms(std::vector<glm::mat4>& transforms, glm::mat4 &parentTransform, int jointIdx) const;
    void draw() const override;
    void drawMeshUI(int selectedJointId) override;

    std::vector<glm::mat4> m_joint_transforms =
        {}; // TODO replace all uses of m_joints_world_pos for this variable, as
            // we still get the transforms from it.
            // NOTE ALSO do we really need that when we have the offsetMatrix
            // for m_bonesInfo? -> my theory is that actually offsetMatrix is
            // just a translation for the bone (local space), and m_joint_transforms may be the final world transformation

    void moveVertices(float alpha = 2.0f, float beta = 1.0f);
    void restoreOgVertices();
    void setConstraints(double handleWeight);
    void moveVerticesLap();   // Laplacian deformation towards the handle targets set by setConstraints()

    void updateVbo() {
      glNamedBufferData(m_vbo, m_vertices.size() * sizeof(AnimatedVertex), m_vertices.data(), GL_STATIC_DRAW);
    }
    void setVertAt(int idx, glm::vec3 pos) {
      m_vertices[idx].position = pos;
    }
    size_t getNumVert() const {
      return m_vertices.size();
    }

    std::vector<std::pair<glm::vec3, glm::vec3>> m_deform_pairs; // pairs of old and new positions for the mesh vertices

    protected:
    const aiScene *m_scene = nullptr;
    Assimp::Importer m_importer;
    std::vector<AnimatedVertex> m_vertices = {};
    std::vector<glm::vec3> m_og_vpos = {};
    std::vector<uint32_t> m_indices = {};
    // Welded mesh used by the Laplacian deformation: render vertices that share a position (UV-seam duplicates)
    // map to the same welded vertex, so the surface cannot tear open along the seams.
    std::vector<uint32_t> m_weldId = {};                          // render vertex -> welded vertex
    std::vector<glm::vec3> m_weldedRestPos = {};                  // rest position of each welded vertex
    std::vector<std::vector<uint32_t>> m_weldedOneRing = {};      // neighbours of each welded vertex
    std::vector<glm::mat4> m_joints_local_rotations = {};
    GLuint m_vao = 0, m_vbo = 0, m_ebo = 0;
    GLuint bones_data_ssbo = 0;
    GLuint m_textureID = 0;
    GLsizei m_indexCount = 0;
    glm::mat4 m_globalInverseTransform;
    mutable std::map<std::string, int> m_boneNameToIndexMap; // NOTE here you have the list of bone names and idx
    mutable std::vector<BoneInfo> m_bonesInfo; // NOTE can do m_bonesInfo[boneIdx]
    int rootJointIdx = -1;
    LaplacianSystem m_lapSystem;                                  // factorised once per handle set
    std::vector<glm::vec3> m_lapTargets;                          // target position of each handle


    void parseMeshes();
    void calculateOneRingConnectivity();   // builds the welded mesh (m_weldId, m_weldedRestPos, m_weldedOneRing)
    void recomputeNormals();
    void setupJoints(const std::string& path);
    void setupSkinningWeights(const std::string& path);
    void setPose(const std::string& path);
    void populateBuffers();
    void loadAlbedoTexture(const std::string& meshPath); // TODO is this needed??


    const std::map<PassTag, ShaderKey> shaderKeysMap() const override {
      // TODO see if animated_mesh.vert actually works for a non-animated rigged mesh
      // TODO using static_mesh.vert temporarily
      std::map<PassTag, ShaderKey> key_map = {{PassTag::Hybrid, ShaderKey{"rigged_mesh.vert", "unlit.frag"}}};
      return key_map;
    }
};
