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
#include EAD
#include <stdexcept>
#include <map>
#include <tuple>
#include <cmath>
#include <algorithm>
#include <limits>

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
            aiProcess_GenSmoothNormals);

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
    calculateOneRingConnectivity();
    setupJoints(jointsPath);
    // setupSkinningWeights(weightsPath);
    // setPose(posePath);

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

void RiggedMesh::moveVertices(float alpha, float beta) {
  for (int i = 0; i < m_vertices.size(); ++i) {
    glm::vec3 p0 = m_vertices[i].position;
    int p_idx = -1;
    float min_dist = std::numeric_limits<float>::max();
    for(int j = 0; j < m_deform_pairs.size(); ++j) {
      float dist = glm::length(p0 - m_deform_pairs[j].first);
      if (dist < min_dist) {
        min_dist = dist;
        p_idx = j;
      }
    }
    if (p_idx > -1){
      m_vertices[i].position += std::exp(-std::pow(min_dist, 2.0f)*alpha) * (m_deform_pairs[p_idx].second - m_deform_pairs[p_idx].first)*beta;
    }
  }
  updateVbo();
}

void RiggedMesh::restoreOgVertices() {
  for (int i = 0; i < m_vertices.size(); ++i) {
    m_vertices[i].position = m_og_vpos[i];
  }
  updateVbo();
}

void RiggedMesh::setConstraints(double handleWeight) {
  // One handle per deform pair: the welded vertex closest to the pair's old position. The joint lies INSIDE the
  // body, so the handle vertex must move by the pair's displacement; it must not be moved onto the joint's target.
  std::map<int, glm::vec3> handleTarget;   // welded id -> target (a later pair wins if two pairs pick the same vertex)
  for (const auto& pair : m_deform_pairs) {
    int best = -1;
    float bestDist2 = std::numeric_limits<float>::max();
    for (size_t v = 0; v < m_weldedRestPos.size(); ++v) {
      const glm::vec3 d = m_weldedRestPos[v] - pair.first;
      const float dist2 = glm::dot(d, d);
      if (dist2 < bestDist2) {
        bestDist2 = dist2;
        best = static_cast<int>(v);
      }
    }
    if (best >= 0) handleTarget[best] = m_weldedRestPos[best] + (pair.second - pair.first);
  }

  std::vector<int> handles;
  m_lapTargets.clear();
  for (const auto& [vertex, target] : handleTarget) {
    handles.push_back(vertex);
    m_lapTargets.push_back(target);
  }
  laplacian_build(m_lapSystem, m_weldedOneRing, m_weldedRestPos, handles, handleWeight);
  Log::info("Laplacian deformation: " + std::to_string(handles.size()) + " handles, factorisation " +
            (m_lapSystem.valid ? "ok" : "FAILED"));
}

void RiggedMesh::moveVerticesLap() {
  if (!m_lapSystem.valid) {
    Log::warn("moveVerticesLap: no valid Laplacian system (call setConstraints(handleWeight) with deform pairs first)");
    return;
  }
  std::vector<glm::vec3> welded;
  laplacian_solve(m_lapSystem, m_lapTargets, welded);
  for (size_t i = 0; i < m_vertices.size(); ++i) {
    m_vertices[i].position = welded[m_weldId[i]];   // every copy of a seam vertex gets the same position
  }
  recomputeNormals();
  updateVbo();
}

void RiggedMesh::recomputeNormals() {
  // Smooth normals, accumulated per welded vertex so the shading is continuous across UV seams.
  std::vector<glm::vec3> acc(m_weldedRestPos.size(), glm::vec3(0.f));
  for (size_t i = 0; i + 2 < m_indices.size(); i += 3) {
    const uint32_t a = m_indices[i], b = m_indices[i + 1], c = m_indices[i + 2];
    const glm::vec3 n = glm::cross(m_vertices[b].position - m_vertices[a].position,
                                   m_vertices[c].position - m_vertices[a].position);   // length = 2 * area
    acc[m_weldId[a]] += n;
    acc[m_weldId[b]] += n;
    acc[m_weldId[c]] += n;
  }
  for (size_t i = 0; i < m_vertices.size(); ++i) {
    const glm::vec3 n = acc[m_weldId[i]];
    const float len = glm::length(n);
    if (len > 1e-12f) m_vertices[i].normal = n / len;
  }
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
                m_og_vpos.push_back(v.position);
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

void RiggedMesh::calculateOneRingConnectivity() {
  // 1) Weld: render vertices at the same position (the copies Assimp makes on UV seams) share one id.
  std::map<std::tuple<int64_t, int64_t, int64_t>, uint32_t> ids;
  m_weldId.assign(m_og_vpos.size(), 0);
  m_weldedRestPos.clear();
  for (size_t i = 0; i < m_og_vpos.size(); ++i) {
    const glm::vec3& p = m_og_vpos[i];
    const auto key = std::make_tuple(std::llround(static_cast<double>(p.x) * 1e6),
                                     std::llround(static_cast<double>(p.y) * 1e6),
                                     std::llround(static_cast<double>(p.z) * 1e6));
    auto it = ids.find(key);
    if (it == ids.end()) {
      it = ids.emplace(key, static_cast<uint32_t>(m_weldedRestPos.size())).first;
      m_weldedRestPos.push_back(p);
    }
    m_weldId[i] = it->second;
  }

  // 2) One-ring connectivity between welded vertices.
  m_weldedOneRing.assign(m_weldedRestPos.size(), {});
  auto addEdge = [&](uint32_t u, uint32_t v) {
    if (u != v) m_weldedOneRing[u].push_back(v);
  };
  for (size_t i = 0; i + 2 < m_indices.size(); i += 3) {
    if (m_indices[i] >= m_weldId.size() || m_indices[i + 1] >= m_weldId.size() || m_indices[i + 2] >= m_weldId.size()) {
      continue;
    }
    const uint32_t a = m_weldId[m_indices[i]];
    const uint32_t b = m_weldId[m_indices[i + 1]];
    const uint32_t c = m_weldId[m_indices[i + 2]];
    addEdge(a, b); addEdge(b, a);
    addEdge(b, c); addEdge(c, b);
    addEdge(c, a); addEdge(a, c);
  }
  for (auto& neighbors : m_weldedOneRing) {
    std::sort(neighbors.begin(), neighbors.end());
    neighbors.erase(std::unique(neighbors.begin(), neighbors.end()), neighbors.end());
  }
  Log::info("RiggedMesh: " + std::to_string(m_vertices.size()) + " render vertices, " +
            std::to_string(m_weldedRestPos.size()) + " welded vertices for the Laplacian deformation");
}

void RiggedMesh::setupJoints(const std::string &path) {
  std::ifstream file(path);
  if (!file.is_open()) {
    Log::error("failed to open joints file " + path);
    return;
  }
  std::string line;
  while (std::getline(file, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::stringstream ss(line);
    int index, parent;
    float x, y, z;
    std::string name;
    if (!(ss >> index >> parent >> x >> y >> z >> name)) {
      continue;
    }
    m_boneNameToIndexMap[name] = index;
    if (name == "RootNode") rootJointIdx = index;
    glm::mat4 transform = glm::translate(glm::mat4(1.0f), glm::vec3(x, y, z));
    glm::mat4 offsetMatrix = glm::inverse(transform);

    BoneInfo bi(offsetMatrix);
    bi.parent = parent;
    bi.index = index;
    bi.finalTransformationMatrix = transform;
    m_bonesInfo.push_back(bi);
    m_joint_transforms.push_back(transform);
  }
  // m_joint_transforms.resize(m_bonesInfo.size());
  // std::vector<glm::mat4> transforms;
  // transforms.resize(m_bonesInfo.size());
  // glm::mat4 identity = glm::identity<glm::mat4>();
  // calculateJointsGlobalTransforms(transforms, identity, rootJointIdx);
  // for (int i = 0; i < m_bonesInfo.size(); ++i) {
  //   if (m_bonesInfo[i].parent != -1) {
  //     m_bonesInfo[m_bonesInfo[i].parent].children.push_back(m_bonesInfo[i].index);
  //   }
    // m_joint_transforms[i] = transforms[i];
  // }
}

void RiggedMesh::setupSkinningWeights(const std::string &path) {
  cnpy::NpyArray arr = cnpy::npy_load(path);
  float* data = arr.data<float>();
  size_t numVertices = m_vertices.size();
  for (int i = 0; i < numVertices; ++i) {
    for (int j = 0; j < MAX_NUM_BONES_PER_VERTEX; ++j) {
      int boneId = static_cast<int>(data[i * MAX_NUM_BONES_PER_VERTEX * 2 + j]);
      float weight = data[i * MAX_NUM_BONES_PER_VERTEX * 2 + MAX_NUM_BONES_PER_VERTEX + j];
      if (weight > 0.0f) {
        m_vertices[i].addBoneData(boneId, weight);
      }
    }
  }
}

void RiggedMesh::setPose(const std::string &path) {
  cnpy::NpyArray arr = cnpy::npy_load(path);
  float* data = arr.data<float>();
  m_joints_local_rotations.resize(m_bonesInfo.size());
  for (int i = 0; i < m_bonesInfo.size(); i++) {
    glm::mat4 rot = glm::rotate(glm::identity<glm::mat4>(), data[3*i], {1, 0, 0});
    rot = glm::rotate(rot, data[3*i + 1], {0, 1, 0});
    rot = glm::rotate(rot, data[3*i + 2], {0, 0, 1});
    m_joints_local_rotations[i] = rot;
  }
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
