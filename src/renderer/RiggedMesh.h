#pragma once
#include "animation/SkinningController.h"
#include "renderer/Mesh.h"
#include "renderer/RenderPipeline.h"
#include "animation/Skeleton.h"
#include <assimp/Importer.hpp>
#include <glm/glm.hpp>
#include <glad/glad.h>
#include <map>
#include <string>
#include <vector>
#include "renderer/Deformation.h"
#include "renderer/AnimatedMesh.h"


// TODO define this struct in a more appropriate place (Mesh.h?)
struct Vertex {
  glm::vec3 position;
  glm::vec3 normal;
  glm::vec2 uv;

  // TODO temporary and must be removed in later versions
  std::array<unsigned int,MAX_NUM_BONES_PER_VERTEX> bonesIDs = {0,0,0,0};
  std::array<float, MAX_NUM_BONES_PER_VERTEX> weights = {0,0,0,0};
  void addBoneData(unsigned int boneID, float weight) {
    for (unsigned int i = 0; i < MAX_NUM_BONES_PER_VERTEX; i++) {
      if (weights[i] == 0.0f) {
        bonesIDs[i] = boneID;
        weights[i]  = weight;
        return;
      }
    }
  } // since SkinningController already deals with the vertex weights, we don't need the bloated AnimatedVertex
};

// TODO this class and AnimatedMesh have some DISGUSTING code duplication. This ends up as technical debt for solving later.
// NOTE throughout the code for this class, the words "joint" and "bone" come up, but they actually mean the same thing
// BUG there seems to have some kind of mismatch between the input files, so the mesh ends up not rendering well
class RiggedMesh : public Mesh {
  public:
    explicit RiggedMesh(const std::string& objPath, const std::string& jointsPath);//, const std::string& weightsPath, const std::string& posePath);
    ~RiggedMesh() override;
    void uploadUniforms(const Shader& shader, const RenderContext& ctx) const override;
    void draw() const override;
    void drawMeshUI(int selectedJointId) override;
    Skeleton& skeleton() { return m_skeleton; }
    const Skeleton& skeleton() const { return m_skeleton; }
    void skinningLBS();
    glm::vec3 getBindJointPoisition(int jointId) const;

    // std::vector<glm::mat4> m_joint_transforms =
    //     {}; // TODO replace all uses of m_joints_world_pos for this variable, as
    //         // we still get the transforms from it.
    //         // NOTE ALSO do we really need that when we have the offsetMatrix
    //         // for m_bonesInfo? -> my theory is that actually offsetMatrix is
    //         // just a translation for the bone (local space), and m_joint_transforms may be the final world transformation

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

    std::vector<glm::vec3> m_og_vpos = {};
    // Welded mesh used by the Laplacian deformation: render vertices that share a position (UV-seam duplicates)
    // map to the same welded vertex, so the surface cannot tear open along the seams.
    std::vector<uint32_t> m_weldId = {};                          // render vertex -> welded vertex
    std::vector<glm::vec3> m_weldedRestPos = {};                  // rest position of each welded vertex
    std::vector<std::vector<uint32_t>> m_weldedOneRing = {};      // neighbours of each welded vertex
    std::vector<glm::mat4> m_joints_local_rotations = {};

  protected:
    Skeleton m_skeleton;
    SkinningController m_skinningController;

    // Assimp
    const aiScene *m_scene = nullptr;
    Assimp::Importer m_importer;

    std::vector<Vertex> m_bindVertices;
    std::vector<Vertex> m_vertices = {};
    std::vector<uint32_t> m_indices = {};
    // std::vector<glm::mat4> m_joints_local_rotations = {};
    GLuint m_vao = 0, m_vbo = 0, m_ebo = 0;
    // GLuint bones_data_ssbo = 0;
    GLuint m_textureID = 0;
    GLsizei m_indexCount = 0;
    glm::mat4 m_globalInverseTransform{1.0f};
    // mutable std::map<std::string, int> m_boneNameToIndexMap; // NOTE here you have the list of bone names and idx
    // mutable std::vector<BoneInfo> m_bonesInfo; // NOTE can do m_bonesInfo[boneIdx]
    // int rootJointIdx = -1;

    // TODO use skeleton.loadFromFile()
    // void setupJoints(const std::string& path);
    // void setupSkinningWeights(const std::string& path);
    // TODO use fabrik (external method that applies a pose to m_skeleton)
    // void setPose(const std::string& path);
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
