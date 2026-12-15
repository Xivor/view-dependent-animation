#include "RiggedMesh.h"
#include "RenderPipeline.h"
#include "animation/skinning_weight_generation/DistanceBasedWeightGenerator.h"
#include "cnpy.h"
#include "glm/ext/matrix_transform.hpp"
#include "renderer/AnimatedMesh.h"
#include "renderer/Shader.h"
#include "renderer/TextureLoader.h"
#include <assimp/postprocess.h>
#include <assimp/Importer.hpp>
#include <fstream>
#include <stdexcept>

using namespace std;

// ####################
// ####################
//      PUBLIC
// ####################
// ####################

RiggedMesh::RiggedMesh(const std::string &objPath, const std::string &jointsPath) {//, const std::string &weightsPath, const std::string& posePath) {
    m_scene = m_importer.ReadFile(objPath,
            aiProcess_CalcTangentSpace|
            aiProcess_Triangulate           |
            aiProcess_JoinIdenticalVertices |
            aiProcess_SortByPType           |
            aiProcess_GenNormals);

    if (!m_scene || !m_scene->HasMeshes()) {
        Log::error("no meshes found in path: " + objPath);
        return;
    }

    parseMeshes();
    m_bindVertices = m_vertices;
    if (!m_skeleton.loadFromFile(jointsPath)) {
      Log::error("Failed to load skeleton");
      return;
    }
    vector<glm::vec3> bindPositions;
    for (const Vertex &v : m_bindVertices) bindPositions.push_back(v.position);

    DistanceBasedWeightGenerator generator(4, 2.0f);
    m_skinningController = generator.generate(bindPositions, m_skeleton);
    m_vertices = m_bindVertices;
    // setupSkinningWeights(weightsPath);
    populateBuffers();
    loadAlbedoTexture(objPath);

    // DEBUG
    // m_skeleton.jointLocal = m_skeleton.bindLocal;
    // m_skeleton.updateLocalToGlobal();
    // skinningLBS();
    // float maxDifference = 0.0f;

    // for (std::size_t i = 0; i < m_vertices.size(); ++i)
    // {
    //   float difference = glm::length(
    //     m_vertices[i].position -
    //     m_bindVertices[i].position
    //   );

    //   maxDifference = std::max(maxDifference, difference);
    // }

    // std::cout << "Bind-pose LBS maximum error: "
    //           << maxDifference << '\n';
    // cout << "controller indices num: " << m_skinningController.rigIndexToSkeletonIndex.size() << endl;
    // cout << "vertices num: " << m_vertices.size() << endl;
    // DEBUG END
}

RiggedMesh::~RiggedMesh() {
  glDeleteBuffers(1, &m_ebo);
  glDeleteBuffers(1, &m_vbo);
  glDeleteVertexArrays(1, &m_vao);
  if (m_textureID) glDeleteTextures(1, &m_textureID);
}

void RiggedMesh::uploadUniforms(const Shader &shader, const RenderContext &ctx) const {
  Mesh::uploadUniforms(shader, ctx);
  // glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 2, bones_data_ssbo);
  // for (int i = 0; i < m_bonesInfo.size(); ++i) {
  //   // shader.set(("gBones["+std::to_string(i)+"]").c_str(), m_bonesInfo[i].finalTransformationMatrix * m_bonesInfo[i].offsetMatrix);
  //   shader.set(("gBones["+std::to_string(i)+"]").c_str(), glm::identity<glm::mat4>());
  // }
  shader.set("hasTexture", m_textureID != 0 ? 1 : 0);
  shader.set("albedoTexture", 0);
  if (m_textureID != 0) {
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, m_textureID);
  }
}

void RiggedMesh::draw() const {
  glBindVertexArray(m_vao);
  glDrawElements(GL_TRIANGLES, m_indexCount, GL_UNSIGNED_INT, nullptr);
}

void RiggedMesh::drawMeshUI(int selectedJointId) {
  // TODO update with skeleton info
  // if (m_bonesInfo.empty()) {
  //   ImGui::TextDisabled("No joints.");
  //   return;
  // }
  ImGui::Text("Joints");
  ImGui::Separator();
  for (int i = 0; i < m_skeleton.jointGlobal.size(); ++i) {
    glm::vec3 jointPos = glm::vec3(m_skeleton.jointGlobal[i][3]);
    std::string label = "Joint " + std::to_string(i) + ": " + glm::to_string(jointPos);
    bool selected = (selectedJointId == i);
    if (selected) {
      ImGui::TextColored(
        ImVec4(0.0f, 1.0f, 0.0f, 1.0f),
        "%s (Selected)",
        label.c_str()
      );
    }
    else {
      ImGui::Text("%s", label.c_str());
    }
    ImGui::Separator();

    if (ImGui::CollapsingHeader(
          "Camera Recovery",
          ImGuiTreeNodeFlags_DefaultOpen)) {

    }
  }
}

void RiggedMesh::skinningLBS() {
    const std::size_t vertexCount =
        m_bindVertices.size();

    const std::size_t rigJointCount =
        m_skinningController.inverseBindMatrices.size();

    if (vertexCount == 0 || rigJointCount == 0)
        return;

    // ------------------------------------------------
    // 1. Validate controller dimensions
    // ------------------------------------------------

    if (m_skinningController.vertexToJointDependence.size()
        != vertexCount)
    {
        throw std::runtime_error(
            "Skinning controller vertex count does not match mesh."
        );
    }

    if (m_skinningController.rigIndexToSkeletonIndex.size()
        != rigJointCount)
    {
        throw std::runtime_error(
            "Invalid rig-to-skeleton mapping."
        );
    }

    // ------------------------------------------------
    // 2. Calculate transformation matrices
    // ------------------------------------------------

    std::vector<glm::mat4> transformationMatrices(
        rigJointCount
    );

    std::vector<glm::mat3> normalMatrices(
        rigJointCount
    );

    for (std::size_t k = 0; k < rigJointCount; ++k)
    {
        // Find corresponding joint in the global skeleton.
        const int skeletonIndex =
            m_skinningController.rigIndexToSkeletonIndex[k];

        if (skeletonIndex < 0 ||
            skeletonIndex >= static_cast<int>(m_skeleton.size()))
        {
            throw std::runtime_error(
                "Invalid skeleton index in skinning controller."
            );
        }

        // Get inverse bind matrix.
        const glm::mat4& inverseBind =
            m_skinningController.inverseBindMatrices[k];

        // Get current global joint transform.
        const glm::mat4& jointCurrent =
            m_skeleton.jointGlobal[skeletonIndex];

        // Current joint transform relative to bind pose.
        transformationMatrices[k] =
            jointCurrent * inverseBind;

        // Precompute normal transformation.
        const glm::mat3 linearTransform(
            transformationMatrices[k]
        );

        const float determinant =
            glm::determinant(linearTransform);

        if (std::abs(determinant) < 1e-8f)
        {
            throw std::runtime_error(
                "Singular skinning transformation matrix."
            );
        }

        normalMatrices[k] =
            glm::transpose(glm::inverse(linearTransform));
    }

    // ------------------------------------------------
    // 3. Deform mesh vertices
    // ------------------------------------------------

    if (m_vertices.size() != vertexCount)
        m_vertices.resize(vertexCount);

    for (std::size_t vertexIndex = 0;
         vertexIndex < vertexCount;
         ++vertexIndex)
    {
        // Original vertex.
        const Vertex& bindVertex =
            m_bindVertices[vertexIndex];

        // Destination vertex.
        Vertex& deformedVertex =
            m_vertices[vertexIndex];

        // Preserve attributes not affected by LBS,
        // such as texture coordinates.
        deformedVertex = bindVertex;

        const auto& dependencies =
            m_skinningController.vertexToJointDependence[vertexIndex];

        glm::vec3 accumulatedPosition(0.0f);
        glm::vec3 accumulatedNormal(0.0f);

        float totalWeight = 0.0f;

        // ------------------------------------------------
        // 4. Blend transformations of influencing joints
        // ------------------------------------------------

        for (const SkinningWeightInfo& dependence : dependencies)
        {
            // Local rig index.
            const int rigJointIndex =
                dependence.jointIndex;

            const float weight =
                dependence.weight;

            if (rigJointIndex < 0 ||
                rigJointIndex >= static_cast<int>(rigJointCount))
            {
                throw std::runtime_error(
                    "Invalid joint index in vertex skinning data."
                );
            }

            if (weight <= 0.0f)
                continue;

            const glm::mat4& T =
                transformationMatrices[rigJointIndex];

            // Transform original bind-pose position.
            const glm::vec3 transformedPosition =
                glm::vec3(
                    T * glm::vec4(
                        bindVertex.position,
                        1.0f
                    )
                );

            // Transform original bind-pose normal.
            const glm::vec3 transformedNormal =
                normalMatrices[rigJointIndex] *
                bindVertex.normal;

            accumulatedPosition +=
                weight * transformedPosition;

            accumulatedNormal +=
                weight * transformedNormal;

            totalWeight += weight;
        }

        // ------------------------------------------------
        // 5. Normalize accumulated results
        // ------------------------------------------------

        if (totalWeight > 1e-8f)
        {
            accumulatedPosition /= totalWeight;
            accumulatedNormal /= totalWeight;

            deformedVertex.position =
                accumulatedPosition;

            if (glm::dot(
                accumulatedNormal,
                accumulatedNormal
            ) > 1e-12f)
            {
                deformedVertex.normal =
                    glm::normalize(accumulatedNormal);
            }
            else
            {
                deformedVertex.normal =
                    bindVertex.normal;
            }
        }
        else
        {
            // No valid influence: preserve the bind vertex.
            deformedVertex.position =
                bindVertex.position;

            deformedVertex.normal =
                bindVertex.normal;
        }
    }

    // ------------------------------------------------
    // 6. Upload updated vertices to the GPU
    // ------------------------------------------------

    glNamedBufferSubData(
        m_vbo,
        0,
        static_cast<GLsizeiptr>(
            m_vertices.size() * sizeof(Vertex)
        ),
        m_vertices.data()
    );
}

glm::vec3 RiggedMesh::getBindJointPoisition(int jointId) const {
  int index = m_skeleton.findJoint(jointId);
  if (index < 0) throw std::runtime_error("Unknown joint ID");
  return glm::vec3(m_skeleton.bindGlobal[index][3]);
}

// ####################
// ####################
//      PROTECTED
// ####################
// ####################

void RiggedMesh::parseMeshes() {
    m_globalInverseTransform = glm::inverse(aiMat4ToGlmMat4(m_scene->mRootNode->mTransformation));
    unsigned int baseVertex = 0;
    Log::info("scene " + (!std::string(m_scene->mName.data).empty() ? std::string(m_scene->mName.data) : "Untitled") + " : ");
    unsigned int count = 0;
    for (unsigned int i = 0; i < m_scene->mNumMeshes; i++) {
        const aiMesh* mesh = m_scene->mMeshes[i];
        Log::info("mesh " + std::string(mesh->mName.data) + " : ");
        if (mesh->HasPositions() && mesh->HasNormals()) {
            Log::info(" - has " + std::to_string(mesh->mNumVertices) + " vertices");
            for (unsigned int j = 0; j < mesh->mNumVertices; j++) {
                const aiVector3D& p = mesh->mVertices[j];
                const aiVector3D& n = mesh->mNormals[j];
                glm::vec2 uv{0.f};
                if (mesh->HasTextureCoords(0))
                    uv = {mesh->mTextureCoords[0][j].x, mesh->mTextureCoords[0][j].y};
                Vertex v;
                v.position = glm::vec3(p.x, p.y, p.z);
                v.normal   = glm::vec3(n.x, n.y, n.z);
                v.uv       = uv;
                m_vertices.push_back(v);
            }
        }
        else {
            Log::info(" - no mesh found");
        }

        if (mesh->HasFaces()) {
            Log::info(" - has " + std::to_string(mesh->mNumFaces) + " faces");
            for (unsigned int j = 0; j < mesh->mNumFaces; j++) {
                const aiFace& face = mesh->mFaces[j];
                assert(face.mNumIndices == 3);
                m_indices.push_back(baseVertex + face.mIndices[0]);
                m_indices.push_back(baseVertex + face.mIndices[1]);
                m_indices.push_back(baseVertex + face.mIndices[2]);
            }
        }
        else {
            Log::info(" - no faces");
        }
        baseVertex += mesh->mNumVertices;
    }
    m_indexCount = static_cast<GLsizei>(m_indices.size());
}

void RiggedMesh::populateBuffers() {
  glCreateVertexArrays(1, &m_vao);
  glCreateBuffers(1, &m_vbo);
  glCreateBuffers(1, &m_ebo);

  glNamedBufferData(m_vbo,m_vertices.size()*sizeof(Vertex),m_vertices.data(),GL_DYNAMIC_DRAW);
  glNamedBufferData(m_ebo,m_indices.size()* sizeof(uint32_t),m_indices.data(),GL_STATIC_DRAW);

  glVertexArrayVertexBuffer (m_vao,0,m_vbo,0,sizeof(Vertex));
  glVertexArrayElementBuffer(m_vao,m_ebo);

  glEnableVertexArrayAttrib (m_vao,POSITION_LOCATION);
  glVertexArrayAttribFormat (m_vao,POSITION_LOCATION,3,GL_FLOAT,GL_FALSE,offsetof(Vertex, position));
  glVertexArrayAttribBinding(m_vao,POSITION_LOCATION,0);

  glEnableVertexArrayAttrib (m_vao,NORMAL_LOCATION);
  glVertexArrayAttribFormat (m_vao,NORMAL_LOCATION,3,GL_FLOAT,GL_FALSE,offsetof(Vertex, normal));
  glVertexArrayAttribBinding(m_vao,NORMAL_LOCATION,0);

  glEnableVertexArrayAttrib (m_vao, UV_LOCATION);
  glVertexArrayAttribFormat (m_vao, UV_LOCATION, 2, GL_FLOAT, GL_FALSE, offsetof(Vertex, uv));
  glVertexArrayAttribBinding(m_vao, UV_LOCATION, 0);

  // struct VertexBoneData {
  //   unsigned int ids[MAX_NUM_BONES_PER_VERTEX];
  //   float weights[MAX_NUM_BONES_PER_VERTEX];
  // };

  // auto allBones = std::vector<VertexBoneData>(m_vertices.size(),VertexBoneData());

  // for (int i = 0 ; i < m_vertices.size(); i++) {
  //   // fill boneIDs
  //   auto bone = VertexBoneData{};
  //   for (int j = 0; j < MAX_NUM_BONES_PER_VERTEX; j++) {
  //     bone.ids[j] = m_vertices[i].bonesIDs[j];
  //     bone.weights[j] = m_vertices[i].weights[j];
  //   }
  //   allBones[i] = bone;
  // }

  // glCreateBuffers(1, &bones_data_ssbo);
  // glNamedBufferData(bones_data_ssbo, allBones.size() * sizeof(VertexBoneData), allBones.data(), GL_STATIC_DRAW);

  // glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 2, bones_data_ssbo);
}

void RiggedMesh::loadAlbedoTexture(const std::string &meshPath) {
  if (!m_scene || m_scene->mNumMaterials == 0) return;

  std::string dir = meshPath.substr(0, meshPath.find_last_of("/\\"));

  for (unsigned int i = 0; i < m_scene->mNumMaterials && m_textureID == 0; i++) {
    const aiMaterial* mat = m_scene->mMaterials[i];
    aiString texPath;
    if (mat->GetTexture(aiTextureType_DIFFUSE, 0, &texPath) != AI_SUCCESS) continue;

    std::string texStr = texPath.C_Str();

    if (!texStr.empty() && texStr[0] == '*') {
      // Embedded texture — stored by index inside the FBX
      int idx = std::stoi(texStr.substr(1));
      if (idx < 0 || idx >= static_cast<int>(m_scene->mNumTextures)) continue;
      const aiTexture* emb = m_scene->mTextures[idx];
      if (emb->mHeight == 0) {
        // Compressed blob (PNG/JPG/…) – mWidth is the byte count
        m_textureID = TextureLoader::loadFromMemory(
          reinterpret_cast<const unsigned char*>(emb->pcData),
          static_cast<int>(emb->mWidth));
      }
    } else {
      // External file relative to the mesh directory
      std::string fullPath = dir + "/" + texStr;
      m_textureID = TextureLoader::loadFromFile(fullPath);
    }

    if (m_textureID != 0)
      Log::info("AnimatedMesh: loaded albedo texture from '" + texStr + "'");
    else
      Log::warn("AnimatedMesh: could not load texture '" + texStr + "'");
  }
}
